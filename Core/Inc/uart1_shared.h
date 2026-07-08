#ifndef __UART1_SHARED_H
#define __UART1_SHARED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void UART1_SharedInit(void);
void UART1_SharedWriteString(const char *text);

#ifdef __cplusplus
}
#endif

#endif /* __UART1_SHARED_H */