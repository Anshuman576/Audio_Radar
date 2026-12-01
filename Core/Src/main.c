#include "main.h"
#include "arm_math.h"
#include "stm32g474xx.h"

void clock_setup(void);
void peripheral_setup(void);
void TOAD(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2);
void TOAD_arm(int16_t *adc1 , int16_t *adc2 , int64_t *corr , volatile int8_t *angle, volatile int32_t *peak ,volatile int64_t *a);
void TOAD_PHAT(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2);
void mean_finder(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2 ,int m,int n , int32_t *offset_1 , int32_t *offset_2);


volatile uint32_t ADC_buff[1024]__attribute__((aligned(4)));
volatile uint32_t ADC_buff2[1024]__attribute__((aligned(4)));
int16_t mic1[512];
int16_t mic2[512];
int16_t mic3[512];
int16_t mic4[512];

int32_t adc1_Offset=2028;
int32_t adc2_Offset=2028;
int32_t adc3_Offset=2028;
int32_t adc4_Offset=2028;

int64_t correlation[60];
int64_t correlation2[60];

volatile int8_t aziumth=0;
volatile int8_t elevation=0;
volatile int32_t peak_value=0;
volatile int32_t peak_value2=0;
volatile int64_t age=0;
volatile int64_t age2=0;

volatile uint32_t corr_cycles = 0;

static const int8_t loc_deg_LUT [60]={
	-90, -84, -74, -68, -63, -59, -55, -52, -49, -46,
    -43, -41, -38, -36, -33, -31, -29, -26, -24, -22,
    -20, -18, -16, -14, -12, -10,  -8,  -6,  -4,  -2,
      0,   2,   4,   6,   8,  10,  12,  14,  16,  18,
     20,  22,  24,  26,  29,  31,  33,  36,  38,  41,
     43,  46,  49,  52,  55,  59,  63,  68,  74,  84
	};


arm_rfft_fast_instance_f32 fftInstance;


int main(void)
{
 clock_setup();
 peripheral_setup();
 
CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
DWT->CYCCNT = 0;
DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

//arm_rfft_fast_init_f32(&fftInstance , 512);
 
 
  while (1)
  {
	  if((DMA1->ISR >> 2)&1u){
		DMA1->IFCR |= 1u << 2; //Half transfer
		mean_finder(ADC_buff , mic1, mic2 ,0, 512,&adc1_Offset , &adc2_Offset);
		TOAD_arm(mic1, mic2 , correlation , &aziumth , &peak_value ,&age );
		//TOAD_PHAT(ADC_buff , mic1, mic2);
	}
	  
	  
	  
    if((DMA1->ISR >> 1)&1u){
		DMA1->IFCR |= 1u << 1; //Full transfer complete
		uint32_t start = DWT->CYCCNT;
		mean_finder(ADC_buff , mic1, mic2 , 512,1024,&adc1_Offset , &adc2_Offset);
		TOAD_arm(mic1, mic2 , correlation , &aziumth , &peak_value ,&age);
		//TOAD_PHAT(ADC_buff , mic1, mic2);
		corr_cycles = DWT->CYCCNT - start;

	}
	if((DMA1->ISR >> 5)&1u && (DMA1->ISR >> 1)&1u){ // full transfer complete of adc 3 as well as adc 2
		DMA1->IFCR |= 1u << 5; //Full transfer complete
		mean_finder(ADC_buff2 , mic3, mic4 , 512,1024,&adc3_Offset , &adc4_Offset);
		TOAD_arm(mic2, mic3 , correlation2 , &elevation , &peak_value2 ,&age2);

	}
	
	
  }
  
}


void mean_finder(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2 ,int m,int n , int32_t *offset_1 , int32_t *offset_2){
	int32_t s1 =0, s2 =0;
	for(int i=m ,p=0; i<n ;i++,p++){
		 uint32_t w=buff[i];
         int16_t a=(int16_t)(w & 0xFFFF);
		 int16_t b=(int16_t)(w >> 16);
		 adc1[p]= a ;
		 adc2[p]= b;
		 s1 +=a;
		 s2 +=b;
	}
	 
	int16_t o1 = (int16_t)(s1 >>9) ;
	int16_t o2 = (int16_t)(s2 >>9);
	*offset_1 =o1;
	*offset_2 =o2;
	
	for(int i=69; i<431 ;i++){ // working on a short memory as lags are not going to be less than 70 
		 adc1[i] -= o1 ;
		 adc2[i] -= o2;
	}
	
}

void TOAD(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2){//Normal coorelation
    int8_t lags =0;
	int8_t max_loc=30;
	for (int i = -30 ; i<30 ; i++){
		int64_t conv=0;
		for (int j=100 ; j<400 ; j++){
			 conv += adc1[i+j]*adc2[j];
		}
		correlation[lags]= (int64_t)conv;
		lags++;
	}
	for(int i =0; i<60; i++){
		if(correlation[i]>correlation[max_loc] ){
			max_loc= (int8_t)i;
		}
	}
	if(correlation[max_loc] > 51611){
		aziumth = loc_deg_LUT[max_loc];
	}
	
}


void TOAD_arm(int16_t *adc1 , int16_t *adc2 , int64_t *corr , volatile int8_t *angle, volatile int32_t *peak ,volatile int64_t *a){//arm DSP
    int8_t lags =0;
	int8_t max_loc=30;
	for (int i = -30 ; i<30 ; i++){
		int64_t conv=0;
		arm_dot_prod_q15(&adc1[i + 100], &adc2[100], 300, &conv);
		corr[lags]= (int64_t)conv;
		lags++;
	}
	for(int i =0; i<60; i++){
		if(corr[i]>corr[max_loc] ){
			max_loc= (int8_t)i;
		}
	}
	*peak=(int32_t)(corr[max_loc]>>8);
	   (*a)++;
	if(corr[max_loc] > 90611){
		*angle = (int8_t)loc_deg_LUT[max_loc];
		*a=0;
	}
	
}





/*void TOAD_PHAT(const volatile uint32_t *buff , int16_t *adc1 , int16_t *adc2){//arm DSP
	static float adc_fft1[512];
	static float adc_fft2[512];
	
	static float fft_product[512];
	static float ifft_lag[512];
    
	
	static float x1[512];
    for (int i = 0; i < 360; i++) x1[i] = (float)adc1[70 + i];
    for (int i = 360; i < 512; i++) x1[i] = 0.0f;   // zero padding
    arm_rfft_fast_f32(&fftInstance, x1, adc_fft1, 0);
	
	static float x2[512];
    for (int i = 0; i < 360; i++) x2[i] = (float)adc2[70 + i];
    for (int i = 360; i < 512; i++) x2[i] = 0.0f;   // zero padding
    arm_rfft_fast_f32(&fftInstance, x2, adc_fft2, 0);
	
	arm_cmplx_conj_f32(&adc_fft2[2],&adc_fft2[2],255);
	arm_cmplx_mult_cmplx_f32(&adc_fft1[2], &adc_fft2[2], &fft_product[2],255);
	fft_product[0] = 0;
    fft_product[1] = 0;
	
	for (int k = 1; k < 256; k++) {
    if (k < 2 || k > 30) {                  // about 390 Hz to 5.9 kHz
        fft_product[2*k]     = 0.0f;
        fft_product[2*k + 1] = 0.0f;
        continue;
    }
    float re = fft_product[2*k];
    float im = fft_product[2*k + 1];
    float m  = sqrtf(re*re + im*im) + 1e-6f;
    fft_product[2*k]     = re / m;
    fft_product[2*k + 1] = im / m;
}

	arm_rfft_fast_f32(&fftInstance,fft_product, ifft_lag,1);
	
	int8_t max_loc = 30;                      // table slot, 30 = lag 0
    float  best = ifft_lag[0];
    for (int lag = -30; lag < 30; lag++) {
        float v = ifft_lag[(lag + 512) & 511];    // -30 -> 482, 29 -> 29
        if (v > best) { best = v; max_loc = (int8_t)(lag + 30); }
    }
	aziumth = loc_deg_LUT[max_loc];
    peak_value = (int32_t)(best*1000.0f);
}*/


void clock_setup(void){
//Clock Setup

RCC->APB1ENR1 |= (1u << 28) | (1u<<8); // Power block clk enable and clock recovery
PWR->CR5 &= ~(1u << 8); // Main regulator in boost mode

RCC->CRRCR |= 1u; // HSI48 Clock recovery on
while(!((RCC->CRRCR >> 1)& 1u)){}// Wait till HSI48 is ready

CRS->CFGR = 47999u | (34u << 16) | (2u << 28); // sync source to usb and count
CRS->CR |= (1u << 6) | (1u << 5);// Clock reciovery auto trim on 

RCC->CR |= 1u << 16; // HSE ON 
while(!((RCC->CR >>17)& 1u)){} // Wait for HSE ON 

RCC->PLLCFGR = 3u | (1u << 4) | (85u << 8) | (0u << 16) | (0u <<20) | (0u << 24) | (2u << 27);
		  //8-HSE	   /2      x85 =340      PLLP-DL/7   PLLQ-DL /2   PLLR-DL /2   PLL DIV- 2
RCC->PLLCFGR |= (1u << 16) | (1u <<20) | (1u << 24);
               //PLLP-EN	PLLQ-EN      PLLR-EN
			   
FLASH->ACR = (FLASH->ACR & ~15u)|(7u<<8)|4u ; //Flash Prefetch-EN , Data Cache enabled , Instruction cache enabled , Flash Latency 4ws
while((FLASH->ACR & 15u) != 4u){__asm volatile("nop");}// Wait for flash settings

RCC->CFGR |= (8u << 4) | (4u << 8 ) | (4u << 11); //AHB , APB1 , APB2 clk to /2 for safe startup

RCC->CR |= 1u << 24; //PLL ON 

while(!((RCC->CR >> 25) & 1u)){} // Wait till PLL settle;
 
RCC->CFGR |= 3u; // CLK Source to PLL
while (((RCC->CFGR >>2) & 3u)!= 3){} // Check for PLL Switch
for ( volatile int i=0; i<100 ; i++){__asm volatile("nop");} // wait for 100 cycles

RCC->CFGR &= ~((8u << 4) | (4u << 8 ) | (4u << 11)); // AHB , APB1, APB2 on full scale
 // Clock Setup end
	
}


void peripheral_setup(void){
RCC->AHB1ENR |= 5u; // DMAMUX1 and DMA1 enable
RCC->AHB2ENR |= (3u<<13)|3u; // ADC12 , ADC345 Enable, GPIOA , GPIOB Enable PA1 and PB14
RCC->APB1ENR1|= 1u; // TIM2 Enable
RCC->APB2ENR |=1u;//Opamp Clock

OPAMP1->CSR=(12u<<14)|(3u<<7)|(2u<<5)|1u; // Operational amplifier internal output , high speed mode,VINM0-PA3 and VINP0-PA1
OPAMP2->CSR=(12u<<14)|(3u<<7)|(2u<<5)|(1u<<2)|1u ;// Operational amplifier ,internal output , high speed mode,VINM0-PA5 and VINP1-PB14
OPAMP3->CSR=(12u<<14)|(1u<<7)|(2u<<5)|1u; // Operational amplifier external output , high speed mode,VINM0-PB2 and VINP0-PB0
OPAMP4->CSR=(12u<<14)|(1u<<7)|(2u<<5)|1u ;// Operational amplifier external output , high speed mode,VINM0-PB10 and VINP0-PB13

TIM2->CR1 |= 1u<<7; // Auto reload enable
TIM2->PSC=0;
TIM2->ARR=1699; //  Timer update freq 100kHz
TIM2->CNT=0;
TIM2->EGR=1; // Update the Timer
TIM2->SR &= ~1u; // Clkear the interrup flag
TIM2->DIER |= 1u; // Update interrupt enable;
TIM2->CR2 |= 2u << 4; //Trigger enable	update
//timer is enables at end 

DMAMUX1_Channel0->CCR|=5u; //DMAMUX1 ch0 rout to ADC1
DMA1_Channel1->CCR |= (3u<<12) | (2u << 10)|(2u <<8)|(1u<<7)|(1u<<5); // Memory and peripheral size - 32bit , Memory increment ON , circular mode enabled , Dir- peri to mem
DMA1_Channel1->CNDTR = 1024;
DMA1_Channel1->CPAR = (uint32_t)&ADC12_COMMON->CDR;
DMA1_Channel1->CMAR = (uint32_t)&ADC_buff;
DMA1_Channel1->CCR |=1u;// Enable DMA Channel

DMAMUX1_Channel1->CCR|=37u; //DMAMUX1 ch1 rout to ADC3
DMA1_Channel2->CCR |= (3u<<12) | (2u << 10)|(2u <<8)|(1u<<7)|(1u<<5); // Memory and peripheral size - 32bit , Memory increment ON , circular mode enabled , Dir- peri to mem
DMA1_Channel2->CNDTR = 1024;
DMA1_Channel2->CPAR = (uint32_t)&ADC345_COMMON->CDR;
DMA1_Channel2->CMAR = (uint32_t)&ADC_buff2;
DMA1_Channel2->CCR |=1u;// Enable DMA Channel

//ADC1_IN13 , ADC2_IN16
ADC12_COMMON->CCR |= (3u << 16)|(2u << 14)|(1u<<13); //ADC CLK HCLK/4 Sync- 43MHZ , MDMA mode- 12 bit resolution, DMA - Circular mode 

ADC1->CR =0; // ADC wakeup from powerdown
ADC1->CR = (1u << 28); // Voltage regulator enable
for (volatile int i = 0; i < 5000; i++){ __asm volatile("nop"); }// wait for regulator to boost
ADC1->CR |= (1u<<31);// Start ADC Calibration
while(ADC1->CR >> 31){__asm volatile("nop");} // wait for calibration to finish 
ADC1->CFGR |= (1u << 10) | (11u << 5); // Enable Trigger , event TIM2_trig
ADC1->SMPR2 = (1u<<9); //channel 13 sampling time 6.5 Clk cycle 
ADC1->SQR1=(13u << 6); //set 1st conversion as Channel 13 , regualr channel seq length 1

ADC2->CR =0; // ADC wakeup from powerdown
ADC2->CR = (1u << 28); // Voltage regulator enable
for (volatile int i = 0; i < 5000; i++){ __asm volatile("nop"); }// wait for regulator to boost
ADC2->CR |= (1u<<31);// Start ADC Calibration
while(ADC2->CR >> 31){__asm volatile("nop");} // wait for calibration to finish 
ADC2->SMPR2 = (1u<<18); //channel 16 sampling time 6.5 Clk cycle 
ADC2->SQR1=(16u << 6); //set 1st conversion as Channel 16 , regualr channel seq length 1

ADC12_COMMON->CCR |= 6u; // Select Dual regular mode only

ADC1->CR |= 1u; // Enable ADC 
while(! (ADC1->ISR & 1u)){__asm volatile("nop");} // wait for ADC to be ready
ADC2->CR |= 1u; // Enable ADC 
while(! (ADC2->ISR & 1u)){__asm volatile("nop");} // wait for ADC to be ready



//ADC3_IN1 - PB1 , ADC4_IN3 - PB12
ADC345_COMMON->CCR |= (3u << 16)|(2u << 14)|(1u<<13); //ADC CLK HCLK/4 Sync- 43MHZ , MDMA mode- 12 bit resolution, DMA - Circular mode 

ADC3->CR =0; // ADC wakeup from powerdown
ADC3->CR = (1u << 28); // Voltage regulator enable
for (volatile int i = 0; i < 5000; i++){ __asm volatile("nop"); }// wait for regulator to boost
ADC3->CR |= (1u<<31);// Start ADC Calibration
while(ADC3->CR >> 31){__asm volatile("nop");} // wait for calibration to finish 
ADC3->CFGR |= (1u << 10) | (11u << 5); // Enable Trigger , event TIM2_trig
ADC3->SMPR1 = (1u<<3); //channel 1 sampling time 6.5 Clk cycle 
ADC3->SQR1=(1u << 6); //set 1st conversion as Channel 1 , regualr channel seq length 1

ADC4->CR =0; // ADC wakeup from powerdown
ADC4->CR = (1u << 28); // Voltage regulator enable
for (volatile int i = 0; i < 5000; i++){ __asm volatile("nop"); }// wait for regulator to boost
ADC4->CR |= (1u<<31);// Start ADC Calibration
while(ADC4->CR >> 31){__asm volatile("nop");} // wait for calibration to finish 
ADC4->SMPR1 = (1u<<9); //channel 3 sampling time 6.5 Clk cycle 
ADC4->SQR1=(3u << 6); //set 1st conversion as Channel 3 , regualr channel seq length 1

ADC345_COMMON->CCR |= 6u; // Select Dual regular mode only

ADC3->CR |= 1u; // Enable ADC 
while(! (ADC3->ISR & 1u)){__asm volatile("nop");} // wait for ADC to be ready
ADC4->CR |= 1u; // Enable ADC 
while(! (ADC4->ISR & 1u)){__asm volatile("nop");} // wait for ADC to be ready

ADC1->CR|=(1u<<2);//Start / Arm ADC1
ADC3->CR|=(1u<<2);//Start / Arm ADC3

TIM2->CR1 |= 1u; // Enable Timer
}











void Error_Handler(void)
{
  
  __disable_irq();
  while (1)
  {
  } /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
  
}
#endif /* USE_FULL_ASSERT */