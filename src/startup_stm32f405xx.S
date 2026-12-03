.syntax unified
.cpu cortex-m4
.thumb

.global g_pfnVectors
.global Reset_Handler
.global Default_Handler

.extern _sidata
.extern _sdata
.extern _edata
.extern _sbss
.extern _ebss
.extern _estack
.extern SystemInit
.extern main

.section .text.Reset_Handler
.type Reset_Handler, %function
Reset_Handler:
  ldr   r0, =_estack
  mov   sp, r0

  ldr   r0, =_sdata
  ldr   r1, =_edata
  ldr   r2, =_sidata
  b     copy_check
copy_loop:
  ldr   r3, [r2], #4
  str   r3, [r0], #4
copy_check:
  cmp   r0, r1
  bcc   copy_loop

  ldr   r0, =_sbss
  ldr   r1, =_ebss
  movs  r2, #0
  b     zero_check
zero_loop:
  str   r2, [r0], #4
zero_check:
  cmp   r0, r1
  bcc   zero_loop

  bl    SystemInit
  bl    main
hang:
  b     hang

.section .text.Default_Handler
.type Default_Handler, %function
Default_Handler:
  b     Default_Handler

.weak NMI_Handler
.thumb_set NMI_Handler, Default_Handler
.weak HardFault_Handler
.thumb_set HardFault_Handler, Default_Handler
.weak MemManage_Handler
.thumb_set MemManage_Handler, Default_Handler
.weak BusFault_Handler
.thumb_set BusFault_Handler, Default_Handler
.weak UsageFault_Handler
.thumb_set UsageFault_Handler, Default_Handler
.weak SVC_Handler
.thumb_set SVC_Handler, Default_Handler
.weak DebugMon_Handler
.thumb_set DebugMon_Handler, Default_Handler
.weak PendSV_Handler
.thumb_set PendSV_Handler, Default_Handler
.weak SysTick_Handler
.thumb_set SysTick_Handler, Default_Handler

.section .isr_vector, "a", %progbits
.type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler
  .rept 67
  .word Default_Handler
  .endr
  .word OTG_FS_IRQHandler
  .rept 14
  .word Default_Handler
  .endr
.size g_pfnVectors, .-g_pfnVectors
