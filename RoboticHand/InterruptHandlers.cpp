#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

// VARIABLES -------------------------------------------
volatile bool DRDY_int1 = false;
volatile bool DRDY_int2 = false;
volatile bool DRDY_int3 = false;
volatile bool DRDY_int4 = false;
volatile bool DRDY_int5 = false;
volatile bool DRDY_int6 = false;

// FUNCTIONS -------------------------------------------

void IRAM_ATTR int1_ISR(){ DRDY_int1 = true; }
void IRAM_ATTR int2_ISR(){ DRDY_int2 = true; }
void IRAM_ATTR int3_ISR(){ DRDY_int3 = true; }
void IRAM_ATTR int4_ISR(){ DRDY_int4 = true; }
void IRAM_ATTR int5_ISR(){ DRDY_int5 = true; }
void IRAM_ATTR int6_ISR(){ DRDY_int6 = true; }