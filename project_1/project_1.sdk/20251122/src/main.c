#include "xparameters.h"
#include "stdio.h"
#include "xil_exception.h"

#include "unistd.h"
#include "math.h"
#include "inttypes.h"

#include "xuartps.h"	// if PS uart is used
//#include "xscutimer.h"  // if PS Timer is used
//#include "xdmaps.h"		// if PS DMA is used
#include "xscugic.h" 	// if PS GIC is used
#include "xil_exception.h"	// if interrupt is used
#include "xil_printf.h"
#include "xtime_l.h"

#include "xstatus.h"
#include "xttcps.h"
#include "xzdma.h"
#include "xparameters.h"
#include "xil_cache.h"

//#include "ff.h"
#include "xsdps.h"



#define OCM_MEMORY XPAR_PS7_OCMC_0_S_AXI_BASEADDR
#define BRAM_MEMORY0 XPAR_AXI_BRAM_CTRL_0_S_AXI_BASEADDR
#define BRAM_MEMORY1 XPAR_AXI_BRAM_CTRL_1_S_AXI_BASEADDR
// --add --

// --add --
#define DDR_MEMORY XPAR_PSU_DDR_0_S_AXI_BASEADDR+0x00020000 // pass all code and data sections

//#define TIMER_DEVICE_ID	XPAR_SCUTIMER_DEVICE_ID
//#define TIMER_LOAD_VALUE 0xFFFFFFFF

//======================================================================
#define INTC_DEVICE_INT_ID		XPAR_SCUGIC_SINGLE_DEVICE_ID

#define ZDMA_DEVICE_ID		XPAR_XZDMA_0_DEVICE_ID /* ZDMA device Id */
#define INTC		XScuGic
#define ZDMA_INTC_DEVICE_ID	XPAR_SCUGIC_SINGLE_DEVICE_ID
					/**< SCUGIC Device ID */
#define ZDMA_INTR_DEVICE_ID	XPAR_XADMAPS_0_INTR /**< ZDMA Interrupt Id */


//#define SIZE		1000000 /**< Size of the data to be transferred */

#define TESTVALUE	0x1230 /**< For writing into source buffer */

int XZDma_SimpleExample(INTC *IntcInstPtr, XZDma *ZdmaInstPtr,
			u16 DeviceId, u16 IntrId);
static int SetupInterruptSystem(INTC *IntcInstancePtr,
				XZDma *InstancePtr, u16 IntrId);
static void DoneHandler(void *CallBackRef);
static void ErrorHandler(void *CallBackRef, u32 Mask);

XScuGic_Config *GicConfig;

//======================================================================

#define POLL_TIMEOUT_COUNTER		1000000U
#define NUM_OF_EVENTS


int debug_flag = 1;		// 1 to print debug message, 0 ffor silent mode (profiling)

XUartPs Uart_PS;		/* Instance of the UART Device */
//XScuTimer Timer;		/* Cortex A9 SCU Private Timer Instance */



XZDma ZDma;		/**<Instance of the ZDMA Device */
static INTC Intc;	/**< XIntc Instance */
XScuGic Gic;			/* PS GIC */

//u8 DstBuf[10000] __attribute__ ((aligned (64)));	/**< Destination buffer */
//u8 SrcBuf[10000] __attribute__ ((aligned (64)));	/**< Source buffer */

volatile static int Done = 0;				/**< Done flag */
volatile static int ErrorStatus = 0;			/**< Error Status flag*/


//XScuTimer_Config *ConfigPtr;
//XScuTimer *TimerInstancePtr = &Timer;
XTime timeHW_ST = 0 ;
XTime timeHW_END = 0 ;


static void DoneHandler(void *CallBackRef)
{
	Done = 1;

}

static void ErrorHandler(void *CallBackRef, u32 Mask)
{
	ErrorStatus = Mask;
}


int SetupInterruptSystem(INTC *IntcInstancePtr,
				XZDma *InstancePtr,
				u16 IntrId)
{
	int Status;

#ifdef XPAR_INTC_0_DEVICE_ID
#ifndef TESTAPP_GEN
	/* Initialize the interrupt controller and connect the ISRs */
	Status = XIntc_Initialize(IntcInstancePtr, ZDMA_INTC_DEVICE_ID);
	if (Status != XST_SUCCESS)
	{

		xil_printf("Failed init intc\r\n");
		return XST_FAILURE;
	}
#endif
	/*
	 * Connect the driver interrupt handler
	 */
	Status = XIntc_Connect(IntcInstancePtr, IntrId,
				(XInterruptHandler)XZDma_IntrHandler, InstancePtr);
	if (Status != XST_SUCCESS)
	{

		xil_printf("Failed connect intc\r\n");
		return XST_FAILURE;
	}
#ifndef TESTAPP_GEN
	/*
	 * Start the interrupt controller such that interrupts are enabled for
	 * all devices that cause interrupts.
	 */
	Status = XIntc_Start(IntcInstancePtr, XIN_REAL_MODE);
	if (Status != XST_SUCCESS)
	{
		return XST_FAILURE;
	}
#endif

	/*
	 * Enable the interrupt for the ZDMA device.
	 */
	XIntc_Enable(IntcInstancePtr, IntrId);
#ifndef TESTAPP_GEN
	Xil_ExceptionInit();
	Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
				(Xil_ExceptionHandler)XIntc_InterruptHandler,
				(void *)IntcInstancePtr);
#endif
#else
#ifndef TESTAPP_GEN
	XScuGic_Config *IntcConfig; /* Config for interrupt controller */

	/*
	 * Initialize the interrupt controller driver
	 */
	IntcConfig = XScuGic_LookupConfig(ZDMA_INTC_DEVICE_ID);
	if (NULL == IntcConfig) {
		return XST_FAILURE;
	}

	Status = XScuGic_CfgInitialize(IntcInstancePtr, IntcConfig,
					IntcConfig->CpuBaseAddress);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/*
	 * Connect the interrupt controller interrupt handler to the
	 * hardware interrupt handling logic in the processor.
	 */
	Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
			(Xil_ExceptionHandler) XScuGic_InterruptHandler,
				IntcInstancePtr);
#endif

	/*
	 * Connect a device driver handler that will be called when an
	 * interrupt for the device occurs, the device driver handler
	 * performs the specific interrupt processing for the device
	 */
	Status = XScuGic_Connect(IntcInstancePtr, IntrId,
			(Xil_ExceptionHandler) XZDma_IntrHandler,
				  (void *) InstancePtr);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/*
	 * Enable the interrupt for the device
	 */
	XScuGic_Enable(IntcInstancePtr, IntrId);
#endif
#ifndef TESTAPP_GEN

	/*
	 * Enable interrupts
	 */
	Xil_ExceptionEnableMask(XIL_EXCEPTION_IRQ);
#endif


	return XST_SUCCESS;
}




void fourbyfour_sw(const uint64_t *in_u64, uint64_t *out_u64, int n_in) {
    // 4 條各自的 16 級移位暫存器
    int16_t a[4][16] = {0};
    int out_idx = 0;
	int8_t c[4][16];
	int8_t temp = 1;
	for(int i = 0;i<4;i++){
		for(int j = 0;j<16;j++){

			c[i][j] = temp;
			temp++;
		}
	}
    for (int k = 0; k < n_in; ++k) {
    	//w = {a0,a1,a2,a3}
        uint64_t w = in_u64[k];
        int16_t a0 = (int16_t)(w >> 48);
        int16_t a1 = (int16_t)(w >> 32);
        int16_t a2 = (int16_t)(w >> 16);
        int16_t a3 = (int16_t)(w >>  0);

        // shift reg
        for (int t = 15; t > 0; --t) {
            a[0][t] = a[0][t-1];
            a[1][t] = a[1][t-1];
            a[2][t] = a[2][t-1];
            a[3][t] = a[3][t-1];
        }
        a[0][0] = a0; a[1][0] = a1; a[2][0] = a2; a[3][0] = a3;


        int16_t mac[16] = {0};

        for (int p = 0; p < 16; ++p) {
            mac[0] += (a[0][p] * c[0][15-p]);//1~16
            mac[1] += a[1][p] * c[0][15-p];
            mac[2] += a[2][p] * c[0][15-p];
            mac[3] += a[3][p] * c[0][15-p];

            mac[4] += a[0][p] * c[1][15-p];//17~32
            mac[5] += a[1][p] * c[1][15-p];
            mac[6] += a[2][p] * c[1][15-p];
            mac[7] += a[3][p] * c[1][15-p];

            mac[8] += a[0][p] * c[2][15-p];//33~48
            mac[9] += a[1][p] * c[2][15-p];
            mac[10] += a[2][p]* c[2][15-p];
            mac[11] += a[3][p]* c[2][15-p];

            mac[12] += a[0][p]* c[3][15-p];//49~64
            mac[13] += a[1][p]* c[3][15-p];
            mac[14] += a[2][p]* c[3][15-p];
            mac[15] += a[3][p]* c[3][15-p];
        }

        // shift 4
        int16_t o0 = (mac[0] + mac[1] + mac[2] + mac[3])>>4;
        int16_t o1 = (mac[4] + mac[5] + mac[6] + mac[7])>>4;
        int16_t o2 = (mac[8] + mac[9] + mac[10] + mac[11])>>4;
        int16_t o3 = (mac[12] + mac[13] + mac[14] + mac[15])>>4;


        // out = {out0,out1,out2,out3}
        uint64_t pack =
            ((uint64_t)(uint16_t)o0 << 48) |
            ((uint64_t)(uint16_t)o1 << 32) |
            ((uint64_t)(uint16_t)o2 << 16) |
            ((uint64_t)(uint16_t)o3 <<  0);

        out_u64[out_idx++] = pack;
    }
}


int MoveDataDMAtest(XScuGic *IntcInstPtr, XZDma *ZdmaInstPtr, u16 DeviceId,
                  u16 IntrId, u64* source, u64* destination, int num)
{
    int Status;
    XZDma_Config *Config;
    XZDma_DataConfig Configure;
    XZDma_Transfer Data;

    // 1. 初始化 ZDMA
    Config = XZDma_LookupConfig(DeviceId);
    if (Config == NULL) {
        xil_printf("ZDMA LookupConfig failed\r\n");
        return XST_FAILURE;
    }

    Status = XZDma_CfgInitialize(ZdmaInstPtr, Config, Config->BaseAddress);
    if (Status != XST_SUCCESS) {
        xil_printf("ZDMA CfgInitialize failed\r\n");
        return XST_FAILURE;
    }

    Status = XZDma_SelfTest(ZdmaInstPtr);
    if (Status != XST_SUCCESS) {
        xil_printf("ZDMA SelfTest failed\r\n");
        return XST_FAILURE;
    }

    // 2. cache：64-bit 長度
    if (!Config->IsCacheCoherent) {
        Xil_DCacheFlushRange((INTPTR)source,      num * sizeof(u64));
        Xil_DCacheInvalidateRange((INTPTR)destination, num * sizeof(u64));
    }

    // 3. 設定 mode / channel config（跟你原本一樣）
    Status = XZDma_SetMode(ZdmaInstPtr, FALSE, XZDMA_NORMAL_MODE);
    if (Status != XST_SUCCESS) {
        xil_printf("ZDMA SetMode failed\r\n");
        return XST_FAILURE;
    }

    Configure.OverFetch    = 1;
    Configure.SrcIssue     = 0x1F;
    Configure.SrcBurstType = XZDMA_INCR_BURST;
    Configure.SrcBurstLen  = 0xF;
    Configure.DstBurstType = XZDMA_INCR_BURST;
    Configure.DstBurstLen  = 0xF;
    Configure.SrcCache     = 0x2;
    Configure.DstCache     = 0x2;
    if (Config->IsCacheCoherent) {
        Configure.SrcCache = 0xF;
        Configure.DstCache = 0xF;
    }
    Configure.SrcQos = 0;
    Configure.DstQos = 0;

    XZDma_SetChDataConfig(ZdmaInstPtr, &Configure);

    // 4. 設定 transfer 描述
    Data.SrcAddr     = (UINTPTR)source;
    Data.DstAddr     = (UINTPTR)destination;
    Data.Size        = num * sizeof(u64);
    Data.SrcCoherent = 1;
    Data.DstCoherent = 1;
    Data.Pause       = 0;

    // 5. 啟動 DMA
    XZDma_Start(ZdmaInstPtr, &Data, 1);

    // 6. 輪詢中斷狀態暫存器，等 DONE
    while (1) {
        u32 IntrStatus = XZDma_IntrGetStatus(ZdmaInstPtr);
        printf("here");
        if (IntrStatus & XZDMA_IXR_DMA_DONE_MASK) {
            // 清掉 DONE 中斷
        	XZDma_IntrClear(ZdmaInstPtr, IntrStatus);
            break;
        }

        if (IntrStatus & XZDMA_IXR_ALL_INTR_MASK) {
            xil_printf("ZDMA error, IntrStatus = 0x%08x\r\n", IntrStatus);
            XZDma_IntrClear(ZdmaInstPtr, IntrStatus);
            return XST_FAILURE;
        }
    }

    // 如果 destination 在 DDR，這裡再做一次 invalidate 也可以
    if (!Config->IsCacheCoherent) {
        Xil_DCacheInvalidateRange((INTPTR)destination, num * sizeof(u64));
    }

    return XST_SUCCESS;
}




int MoveDataDMA64(INTC *IntcInstPtr, XZDma *ZdmaInstPtr, u16 DeviceId,
		u16 IntrId, u64* source, u64* destination, int num)
{
	int Status;

	XZDma_Config *Config;
	XZDma_DataConfig Configure; /* Configuration values */
	XZDma_Transfer Data;
	u32 Index;
	u32 Value;
	/*
	 * Initialize the ZDMA driver so that it's ready to use.
	 * Look up the configuration in the config table,
	 * then initialize it.
	 */
	Config = XZDma_LookupConfig(DeviceId);
	if (NULL == Config) {
		return XST_FAILURE;
	}

	Status = XZDma_CfgInitialize(ZdmaInstPtr, Config, Config->BaseAddress);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}
	/*
	 * Performs the self-test to check hardware build.
	 */
	Status = XZDma_SelfTest(ZdmaInstPtr);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/* Filling the buffer for data transfer */
//	Value = TESTVALUE;
//	for (Index = 0; Index < SIZE/4; Index++) {
//		*(SrcBuf +Index) = Value++;
//	}

	/*
	 * Invalidating destination address and flushing
	 * source address in cache
	 */
	if (!Config->IsCacheCoherent) {
	Xil_DCacheFlushRange((INTPTR)source, num* sizeof(u64));
	Xil_DCacheInvalidateRange((INTPTR)destination, num* sizeof(u64));
	}

	/* ZDMA has set in simple transfer of Normal mode */
	Status = XZDma_SetMode(ZdmaInstPtr, FALSE, XZDMA_NORMAL_MODE);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/* Interrupt call back has been set */
	XZDma_SetCallBack(ZdmaInstPtr, XZDMA_HANDLER_DONE,
				(void *)DoneHandler, ZdmaInstPtr);
	XZDma_SetCallBack(ZdmaInstPtr, XZDMA_HANDLER_ERROR,
				(void *)ErrorHandler, ZdmaInstPtr);
	/*
	 * Connect to the interrupt controller.
	 */
	Status = SetupInterruptSystem(IntcInstPtr, ZdmaInstPtr,
				      IntrId);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/* Enable required interrupts */

	XZDma_EnableIntr(ZdmaInstPtr, (XZDMA_IXR_ALL_INTR_MASK));
	/* Configuration settings */
	Configure.OverFetch = 1;
	Configure.SrcIssue = 0x1F;
	Configure.SrcBurstType = XZDMA_INCR_BURST;
	Configure.SrcBurstLen = 0xF;
	Configure.DstBurstType = XZDMA_INCR_BURST;
	Configure.DstBurstLen = 0xF;
	Configure.SrcCache = 0x2;
	Configure.DstCache = 0x2;
	if (Config->IsCacheCoherent) {
		Configure.SrcCache = 0xF;
		Configure.DstCache = 0xF;
	}
	Configure.SrcQos = 0;
	Configure.DstQos = 0;

	XZDma_SetChDataConfig(ZdmaInstPtr, &Configure);
	/*
	 * Transfer elements
	 */
	Data.DstAddr = (UINTPTR)destination;
	Data.DstCoherent = 1;
	Data.Pause = 0;
	Data.SrcAddr = (UINTPTR)source;
	Data.SrcCoherent = 1;
	Data.Size = num * sizeof(u64); /* Size in bytes */
	XZDma_Start(ZdmaInstPtr, &Data, 1); /* Initiates the data transfer */

	/* Wait till DMA error or done interrupt generated */
	while (!ErrorStatus && (Done == 0));


	if (ErrorStatus) {
		if (ErrorStatus & XZDMA_IXR_AXI_WR_DATA_MASK)
			xil_printf("Error occured on write data channel\n\r");
		if (ErrorStatus & XZDMA_IXR_AXI_RD_DATA_MASK)
			xil_printf("Error occured on read data channel\n\r");
		return XST_FAILURE;
	}


	/* Checking the data transferred */
//	for (Index = 0; Index < SIZE/4; Index++) {
//		if (SrcBuf[Index] != DstBuf[Index]) {
//			return XST_FAILURE;
//		}
//	}

	Done = 0;

	return XST_SUCCESS;
}




int main (void) {

	//printf("zcu-104 1 edition, testing for the different between debug and run mode. \n");
    int Status;
	XUartPs_Config *Config;

	// Initialize UART
	// Look up the configuration in the config table, then initialize it.
	Config = XUartPs_LookupConfig(XPAR_XUARTPS_0_DEVICE_ID);
	if (NULL == Config) {
		return XST_FAILURE;
	}

	Status = XUartPs_CfgInitialize(&Uart_PS, Config, Config->BaseAddress);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	// Initialize timer counter
//	ConfigPtr = XScuTimer_LookupConfig(TIMER_DEVICE_ID);
//
//	Status = XScuTimer_CfgInitialize(TimerInstancePtr, ConfigPtr,
//				 ConfigPtr->BaseAddr);
//	if (Status != XST_SUCCESS) {
//		return XST_FAILURE;
//	}

	// Initialize GIC
	GicConfig = XScuGic_LookupConfig(INTC_DEVICE_INT_ID);
	if (NULL == GicConfig) {
		xil_printf("XScuGic_LookupConfig(%d) failed\r\n",
				INTC_DEVICE_INT_ID);
		return XST_FAILURE;
	}

	Status = XScuGic_CfgInitialize(&Gic, GicConfig,
				       GicConfig->CpuBaseAddress);
	if (Status != XST_SUCCESS) {
		xil_printf("XScuGic_CfgInitialize failed\r\n");
		return XST_FAILURE;
	}

	// Set options for timer/counter 0
	// Load the timer counter register.
	//XScuTimer_LoadTimer(TimerInstancePtr, TIMER_LOAD_VALUE);

	// Start the Scu Private Timer device.
	//XScuTimer_Start(TimerInstancePtr);


	if (debug_flag)
		print("-- Memory Copy Performance test --\r\n");


	int input_num = 32;


	u64 *inputa = (u64 *) DDR_MEMORY + 0x00010000;
	u64 *HardwareOutput = (u64 *) inputa + (sizeof(u64)*input_num);
	u64 *SoftwareOutput = (u64 *) HardwareOutput + (sizeof(u64)*input_num);
	u64 *bram_a_destination;
	u64 *bram_out0_destination;
	bram_a_destination = (u64 *) BRAM_MEMORY1;
	bram_out0_destination = (u64 *) BRAM_MEMORY0;
	volatile u64 *bram0_ptr = (u64 *)BRAM_MEMORY0;
	volatile u64 *bram1_ptr = (u64 *)BRAM_MEMORY1;
	unsigned long long temp = 1;
	unsigned long long one = 1;

    for ( int i = 1 ; i <= input_num ; i++ ){
    	unsigned long long cur_number = temp;
    	for ( int four = 0 ; four < 4 ; four++){
    		cur_number = cur_number << 16;
    		cur_number = cur_number + temp;
    	}
    	temp = temp + one;
    	inputa[i-1] = cur_number;
    }


    XTime t0, t1, t2, t3, t4;
    int sw_done = 0;
    int repeat = 1;



    Xil_Out32(XPAR_MYIP_0_S00_AXI_BASEADDR, 0x00000004) ; // rst = 1


    Xil_Out32(XPAR_MYIP_0_S00_AXI_BASEADDR, 0x00000002) ; // data_in_st = 1
    MoveDataDMA64(&Intc, &ZDma, (u16)ZDMA_DEVICE_ID,ZDMA_INTR_DEVICE_ID, inputa, bram_a_destination, input_num);
    XTime_GetTime(&t0);

    //int dma_tick1 = MoveDataDMA64(&Intc, &ZDma, (u16)ZDMA_DEVICE_ID,ZDMA_INTR_DEVICE_ID, inputa, bram_a_destination, input_num);

    //while(Xil_In32(XPAR_MYIP_0_S00_AXI_BASEADDR + 4) == 0){}
    //sleep(1);
    XTime_GetTime(&t1);


    for(int i = 0;i<repeat;i++){

		Xil_Out32(XPAR_MYIP_0_S00_AXI_BASEADDR, 0x00000001) ; // op_st = 1


		while(Xil_In32(XPAR_MYIP_0_S00_AXI_BASEADDR + 4) == 0) {
/*
			if (!sw_done) {
				fourbyfour_sw(inputa, SoftwareOutput, 32);

				sw_done = 1;   // 只算一次（或拆小塊多次算）
			}
*/
		}

		Xil_Out32(XPAR_MYIP_0_S00_AXI_BASEADDR, 0x00000000) ; // slv_reg0 = 0(no operation)
	}
    XTime_GetTime(&t2);
    fourbyfour_sw(inputa, SoftwareOutput, 32);
    int output_num = input_num -15;
    XTime_GetTime(&t3);
    xil_printf("=== Direct read from BRAM (hardware output) ===\r\n");

    xil_printf("===============================================\r\n");
    MoveDataDMA64(&Intc, &ZDma, (u16)ZDMA_DEVICE_ID,ZDMA_INTR_DEVICE_ID, bram_out0_destination, HardwareOutput, output_num);

    XTime_GetTime(&t4);
    //fourbyfour_sw(inputa, SoftwareOutput, input_num);



    for( int i = 0 ; i < output_num ; i++) {
    	printf("Hard output[%d] = %llu\n", i, HardwareOutput[i]);
    } // for
    for( int i = 15 ; i < input_num ; i++) {
    	printf("Soft output[%d] = %llu\n", i-15, SoftwareOutput[i]);
    } // for
    //******************time********************
    const u64 gticks1 = t1 - t0;
    const u64 us1     = (gticks1 * 1000000ULL) / COUNTS_PER_SECOND;
    const u64 cycles1 = us1 * 50ULL;

    const u64 gticks2 = t2 - t1;
    const u64 us2     = (gticks2 * 1000000ULL) / COUNTS_PER_SECOND;
    const u64 cycles2 = us2 * 50ULL;


    const u64 gticks3 = t3 - t2;
    const u64 us3     = (gticks3 * 1000000ULL) / COUNTS_PER_SECOND;
    const u64 cycles3 = us3 * 50ULL;                                  // 20ns/clk → 50 cycles/us

    const u64 gticks4 = t4 - t3;
    const u64 us4     = (gticks4 * 1000000ULL) / COUNTS_PER_SECOND;
    const u64 cycles4 = us4 * 50ULL;

    const u64 gticks5 = t4 - t0;
    const u64 us5     = (gticks5 * 1000000ULL) / COUNTS_PER_SECOND;
    const u64 cycles5 = us5 * 50ULL;


    printf("(%d rounds) hardware compute time: %llu cycles (~%llu us)\n",repeat, cycles2, us2);
    printf("software compute time: %llu cycles (~%llu us)\n", cycles3, us3);

    printf("total time: %llu cycles (~%llu us)\n", cycles5, us5);
    for( int i = 0 ; i < output_num ; i++) {
    	printf("Hard output2[%d] = %llu\n", i, HardwareOutput[i]);
    } // for
    return 0;
} // main()
