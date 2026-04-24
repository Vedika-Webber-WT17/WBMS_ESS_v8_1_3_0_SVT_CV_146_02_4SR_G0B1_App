///*
// * memory_monitor.c
// *
// *  Created on: Jan 14, 2026
// *      Author: DELL
// */
//
//#include <stdint.h>
//extern void *_sbrk(int incr);
//
//#define STACK_FILL_PATTERN  		0xDEADBEEF
//
///* Symbols from linker script */
//extern uint32_t _estack;
//extern uint32_t _end;      /* End of .bss, start of heap */
//
//volatile uint32_t hf_stack_used;
//volatile uint32_t hf_heap_used;
//volatile uint32_t r0, r1, r2, r3, r12, lr, pc, psr;
//
//static inline uint32_t get_msp(void)
//{
//    uint32_t msp;
//    __asm volatile ("mrs %0, msp" : "=r" (msp));
//    return msp;
//}
//
//void Stack_Paint(void)
//{
//    uint32_t *p = (uint32_t *)&_end;
//    uint32_t *stack_limit = (uint32_t *)get_msp();
//
//    while (p < stack_limit)
//    {
//        *p++ = STACK_FILL_PATTERN;
//    }
//}
//
//
//uint32_t Get_Stack_Usage(void)
//{
//    uint32_t *p = (uint32_t *)&_end;
//
//    while (*p == STACK_FILL_PATTERN && p < (uint32_t *)&_estack)
//    {
//        p++;
//    }
//
//    return (uint32_t)((uint8_t *)&_estack - (uint8_t *)p);
//}
//
//
//uint32_t Get_Heap_Usage(void)
//{
//    return (uint32_t)((uint8_t *)_sbrk(0) - (uint8_t *)&_end);
//}
//
//void hardfault_c(uint32_t *stack)
//{
//    hf_stack_used = Get_Stack_Usage();
//    hf_heap_used  = Get_Heap_Usage();
//
//    r0  = stack[0];
//    r1  = stack[1];
//    r2  = stack[2];
//    r3  = stack[3];
//    r12 = stack[4];
//    lr  = stack[5];
//    pc  = stack[6];
//    psr = stack[7];
//
//    //while (1);
//}
//
