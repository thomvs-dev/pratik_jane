; Boot ROM (R5, docs/bootrom.md): fetch-mapped at PC 0-31 while ROMSEL = 1 (the reset value).
; Runs without SRAM: no loads, no stores, nothing in DMEM.
;   T0 (PC 0):  UART TX on O0 = uio[0]. Sends "PE\n", then echoes every frame T1 hands it.
;   T1 (PC 22): UART RX on I8 = ui[0]; forwards each raw 10-bit frame to T0's mailbox.
; Before RUN the host sets r6 = clock / baud (PDIV) in T0 and T1, and T1's PC to 22.
; 8N1, LSB first. A received frame (start bit in bit 0) is sent back unchanged.
; tools/gen_rom.py turns this file into src/pe_bootrom.vh; the model assembles it too.
        ldi r1, 0x10            ; T0: output window O0, 1 pin
        csrw r1, POUTWIN
        ldi r1, 0x09
        ldih r1, 0x40           ; PMODE: SHIFT, LSB first, idle high
        csrw r1, PMODE
        csrw r6, PDIV
        setoe 1
        ldi r2, 0x50            ; 'P'
        call send
        ldi r2, 0x45            ; 'E'
        call send
        ldi r2, 0x0A            ; '\n'
        call send
echo:   recv r2                 ; raw frame from T1
        push r2
        start_tx 10
        jmp echo
send:   add r2, r2, r2          ; start bit 0 below the data
        bset r2, 9              ; stop bit
        push r2
        start_tx 10             ; blocks while the previous frame is still going
        jr r7
rx:     ldi r1, 0x18            ; T1 (PC 22): input window I8, 1 pin
        csrw r1, PINWIN
        ldi r1, 0x09
        ldih r1, 0x66           ; PMODE: SHIFT, LSB first, majority-3, resync, autopush, idle high
        csrw r1, PMODE
        csrw r6, PDIV
        start_rx 10             ; continuous 10-bit frames
rl:     pull r4
        send r4, 0
        jmp rl
