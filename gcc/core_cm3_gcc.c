/* Clean GCC Cortex-M3 CMSIS core helpers matching Gateway/CORE/core_cm3.h. */
#include <stdint.h>

uint32_t __get_PSP(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, psp" : "=r" (result));
    return result;
}

void __set_PSP(uint32_t topOfProcStack)
{
    __asm volatile ("msr psp, %0" : : "r" (topOfProcStack));
}

uint32_t __get_MSP(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, msp" : "=r" (result));
    return result;
}

void __set_MSP(uint32_t topOfMainStack)
{
    __asm volatile ("msr msp, %0" : : "r" (topOfMainStack));
}

uint32_t __get_BASEPRI(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, basepri_max" : "=r" (result));
    return result;
}

void __set_BASEPRI(uint32_t value)
{
    __asm volatile ("msr basepri, %0" : : "r" (value));
}

uint32_t __get_PRIMASK(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, primask" : "=r" (result));
    return result;
}

void __set_PRIMASK(uint32_t priMask)
{
    __asm volatile ("msr primask, %0" : : "r" (priMask));
}

uint32_t __get_FAULTMASK(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, faultmask" : "=r" (result));
    return result;
}

void __set_FAULTMASK(uint32_t faultMask)
{
    __asm volatile ("msr faultmask, %0" : : "r" (faultMask));
}

uint32_t __get_CONTROL(void)
{
    uint32_t result = 0;
    __asm volatile ("mrs %0, control" : "=r" (result));
    return result;
}

void __set_CONTROL(uint32_t control)
{
    __asm volatile ("msr control, %0" : : "r" (control));
}

uint32_t __REV(uint32_t value)
{
    uint32_t result = 0;
    __asm volatile ("rev %0, %1" : "=r" (result) : "r" (value));
    return result;
}

uint32_t __REV16(uint16_t value)
{
    uint32_t result = 0;
    __asm volatile ("rev16 %0, %1" : "=r" (result) : "r" (value));
    return result;
}

int32_t __REVSH(int16_t value)
{
    uint32_t result = 0;
    __asm volatile ("revsh %0, %1" : "=r" (result) : "r" (value));
    return (int32_t)result;
}

uint32_t __RBIT(uint32_t value)
{
    uint32_t result = 0;
    __asm volatile ("rbit %0, %1" : "=r" (result) : "r" (value));
    return result;
}

uint8_t __LDREXB(uint8_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("ldrexb %0, [%1]" : "=r" (result) : "r" (addr));
    return (uint8_t)result;
}

uint16_t __LDREXH(uint16_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("ldrexh %0, [%1]" : "=r" (result) : "r" (addr));
    return (uint16_t)result;
}

uint32_t __LDREXW(uint32_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("ldrex %0, [%1]" : "=r" (result) : "r" (addr));
    return result;
}

uint32_t __STREXB(uint8_t value, uint8_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("strexb %0, %2, [%1]" : "=&r" (result) : "r" (addr), "r" (value));
    return result;
}

uint32_t __STREXH(uint16_t value, uint16_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("strexh %0, %2, [%1]" : "=&r" (result) : "r" (addr), "r" (value));
    return result;
}

uint32_t __STREXW(uint32_t value, uint32_t *addr)
{
    uint32_t result = 0;
    __asm volatile ("strex %0, %2, [%1]" : "=&r" (result) : "r" (addr), "r" (value));
    return result;
}

int _close(int fd) { (void)fd; return -1; }
int _lseek(int fd, int ptr, int dir) { (void)fd; (void)ptr; (void)dir; return 0; }
int _read(int fd, char *ptr, int len) { (void)fd; (void)ptr; (void)len; return 0; }
int _write(int fd, char *ptr, int len) { (void)fd; (void)ptr; (void)len; return len; }
