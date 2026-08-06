.binarymode TI8X
.include "ti83plus.inc"
.org	$9D93
.db	$BB, $6D

#define ISRVectorTable $8B00		; this choice of address for the ISR vector table fills up 257 bytes in statvars 
#define ISRRedirLocation $8A		; $8A8A is also in statvars

#define STATE_SLOW_PREWRITE $00
#define STATE_FAST_WRITE $01
#define STATE_SLOW_PREREAD $02
#define STATE_FAST_READ $03
#define STATE_SILENT_HILL $04

#define REFLECT_VALUE 9

#define HANDSHAKE_PRE_WRITE %1010
#define HANDSHAKE_PRE_READ %0110

#define DEBUG_RESPONSE_FAILURE 0
#define DEBUG_RESPONSE_SUCCESS 1

#define ISR_RESPONSE_TIMEOUT 5		; number of busywait iterations we wait for the microcontroller to acknowledge a bit during handshaking (works out to (4+7+10+13)/6*5=~28 us)


	call setISR
	
loop:

	ld a, (frameState)
	ld d, 0
	rlca				; shifts a to the left twice, effectively multiplying it by four in eight cycles
	rlca 				; the jp instructions in the vector table are padded with nops to be four bytes a piece  
	ld e, a				; loads the result of the previous multiplication back into de for use as an offset
	ld hl, stateMachineVectorTable
	add hl, de			; hl now contains the address of the appropriate jp instruction in the vector table
	jp (hl)				; jump into the vector table			


slowPreWriteState:

	ld h, HANDSHAKE_PRE_WRITE
	call newReadByteSlow		; the l register is never used in the course of this routine, possibly amend it so that the unused register, instead of a memory address, is used to signal the result
					; of the handshake
	
	ld a, l
	cp DEBUG_RESPONSE_SUCCESS
	jp z, testSuccess
	ld a, STATE_SLOW_PREWRITE	; new state based on handshake failure
	jp firstHandshakeFail
testSuccess:

	ld a, STATE_FAST_WRITE		; new state based on handshake success
					;ld a, STATE_FAST_READ
firstHandshakeFail:

	ld (framestate), a		; update state machine

	jp stateMachineExit



fastWriteState:

	call sendKeyPresses
	ld a, STATE_SLOW_PREREAD
					;ld a, STATE_SLOW_PREWRITE
	ld (framestate), a

	jp stateMachineExit




slowPreReadState:

	ld h, HANDSHAKE_PRE_READ
	call newReadByteSlow
	
	ld a, l
	cp DEBUG_RESPONSE_SUCCESS
	jp z, testSuccessTwo
	ld a, STATE_SLOW_PREWRITE	; new state based on handshake failure
	jp secondHandshakeFail
testSuccessTwo:
	ld a, STATE_FAST_READ		; new state based on handshake success
secondHandshakeFail:

	ld (framestate), a		; update state machine

	jp stateMachineExit





fastReadState:

	call write_screen_mini

	ld a, STATE_SLOW_PREWRITE	; start the next frame from the first state in the machine
					;ld a, STATE_SILENT_HILL
	ld (framestate), a

	jp stateMachineExit



silentHill:

	ld a, STATE_SILENT_HILL
	ld (framestate), a
		
	jp stateMachineExit


stateMachineExit:

	call getkey
	cp $BF
	jp nz, loop

	call removeISR
	ret





stateMachineVectorTable:
	jp slowPreWriteState
	nop
	jp fastWriteState
	nop
	jp slowPreReadState
	nop
	jp fastReadState
	nop
	jp silentHill
	nop				; emergency nop-slide
	nop
	nop
	nop
	nop
	jp stateMachineExit






handshakeResponseISR:

	in a, (0)			; load the a register with the status of the linkport, both lines should be low if the microcontroller successfully acknowledged a bit sent from the calculator
	and $03

	ld a, %00001000			; ack	
	out (3), a
	ld a, %00011000			; reenable linkport interrupt
	out (3), a
	
	ld a, %00000000			; pull both linkport lines high to set up the transfer of the next bit
	out (0), a
	
	ret nz				; return early, without setting the flag, in the event it is not the case both linkport lines are low
	inc e				; set flag that bit was successfully acknowledged
	ret
handshakeResponseISR_end:



					; this new version of the handshake code assumes that the microcontroller will use the linkport interrupt to acknowledge each bit sent from the calculator.
					; It is assumed, while the microcontroller is in a preread or prewrite state, that its GPIO ISR will be triggered upon a falling edge on the tip, as opposed to the 
					; rising edges that as act as sync pulses during the exchange of bit pair sets (a linkport line must be pulled high before it may be used for reading). The controller
					; acknowledges by pulling the other line low (implicitly informing the calculator that the correct bit was received); the order in which the lines get pulled low
					; dictates the value of the bit that the microcontroller ends up registering. If the other line isn't pulled low within a specific duration of time, it can be assumed 
					; the microcontroller is AWOL. This is effectively Texas Instuments' own linkport protocol; while it is relatively slow compared to bit-pair exchange, it
					; lets us use the linkport interrupt for detecting microcontroller acknowledgement signals to save us from the speed and dependability shortcomings of the
					; previous clock/data based handshake method. The clock pulses that the controller was generating during request responses always ended up being either 
					; too long to not trigger the calculator-side timeout or too short for them to be registered altogether, adjusting their duration devolving into an exercise in
					; 80s cycle counting, I'll save that for the bit pair exchange routine.
newReadByteSlow:

	ld a, %00000000			; pull both linkport lines high to set up the transfer of the next bit
	out (0), a

	ld d, 4				; keeps track of the number of data bits exchanged during handshaking 
handshakeMainLoop:

	ld a, 1				; default value to send to the linkport
	rr h				; shifts the next bit of h into the carry flag...
	jp nc, skipShfitHandshake
	rlca				; if we are to send a falling edge on the ring (sending a one), perform this shift so that a contains "2" and resets the ring
skipShfitHandshake:
	out (0), a			; lower either the tip or the ring lines on the linkport to send a zero or a one, respectively

	ld e, 0				; flag for whether or not we have received an acknowledge signal from the microcontroller for this bit yet 
	ld b, ISR_RESPONSE_TIMEOUT	; number of iterations of the below loop we spend waiting for an ack before we decide the microcontroller is AWOL
	ei
waitBitResponse:
	ld a, e				; check if the ISR has gone off and set the flag yet
	cp 1
	jp z, bitAcknowledgeSuccess
	djnz waitBitResponse
	di
	
	ld b, 60			; forces the microcontroller's timeout to go off so that the next falling edge is recognized as the start of another handshake
handshakeFailDelay:
	djnz handshakeFailDelay
	
	ld l, DEBUG_RESPONSE_FAILURE
	ret				; the microcontroller has failed to acknowledge this bit, assume it is AWOL
bitAcknowledgeSuccess:
	di				; this bit has been acknowledged, move on from here

	dec d
	jp nz, handshakeMainLoop

	ld l, DEBUG_RESPONSE_SUCCESS

	ret




setISR:
	di

	ld a, %00001000			; ack any waiting request (1st timer enabled by default)	
	out (3), a

	ld a, %00011000			; disable all sources of interrupts except for linkport	(remember not to reset bit 3, that would enable low power mode)	
	out (3), a
	
	ld hl, ISRVectorTable

	ld a, h
	ld i, a				; the index register has now been prepared	
					
	ld (hl), ISRRedirLocation	; here we set up a 257 byte table in safe memory full of the same value. When the im 2 interrupt gets triggered, the least significant byte of the address it jumps 
	ld de, ISRVectorTable + 1	; to is effectively random (ASM in 28 days got that part wrong). This renders its destination on and byte alignment with the table unknown; the upper and lower nibbles
	ld bc, 256			; of the ISR's true address must be identical
	ldir
	
	ld d, ISRRedirLocation 		; we copy the below ISR redirect to the address pointed to by our table
	ld e, ISRRedirLocation
	ld hl, handshakeResponseISR
	ld bc, handshakeResponseISR_end - handshakeResponseISR
	ldir
	
	im 2
	
	ret




removeISR:

	ld a, %00001011
	out (3), a			; restores the status of the interrupt mask to its default value (low battery mode disabled and the first timer and ON key interrupts enabled)
	ld a, %00000110	
	out (4), a			; set timer frequency back to normal and selects memory map mode 0
	im 1
	ei
	ret



sendKeyPresses:	
	
	ld a, %00000011			; pulling line low to set up next rising edge for microcontroller to react to
	out (0), a
	
keyGroupSelectMask:			
	ld d, %00111110			; Self-modifying code can be used to change this during runtime in response to the appropriate signal from the microcontroller
	ld e, %01111111			; mask to rotate and send to port 1 to select key group
	ld l, $03			; masking out the two least significant bits of a before writing it to the linkport (avoids enabling link assist)

	exx
	ld b, 7				; iterate through all seven groups

iterateGroups:
	exx				; puts the b register used for iterateGroups away into the shadow realm

	rlc e				; rotates mask left into position for this group
	rrc d				; rotates next group bit right into carry flag

	jp c, skipReadGroup		; a group is active if its corresponding bit in the mask is reset
	
	ld a, $FF			; resets keypad before setting group
	out (1),a
	ld a, e
	out (1), a			; applies group mask for current group 
	in a, (1)			; the capacitence of the keypad itself *might* nessesitate a delay before this instruction for accurate keypad reads 
	ld h, a				; stores keypad data away for later retrieval, we want to minimize delay after sending linkport sync pulse so the keypad data read can't take place AFTER sending it

	ld b, 4				; four pairs of bits
	ld a, %00000000			; either line will be read low if they are not pulled high first (writing a *zero* to either bit 0 or 1 of port 0 will pull its associated line *high*)
	out (0), a			; rising edge to trigger gpio interrupt controller-side 
	
	ld a, h				; loads keypad data for this region back into a
	
readGroupLoop:
	
	and l				; apply mask and write to link port
	out (0), a
	
	ld a, h
	rrca				; shifts right the two key status bits we're currently sending into position 
	rrca
	ld h, a
	
	djnz readGroupLoop	
	
	ld a, %00000011			; pulling line low to set up next rising edge for microcontroller to react to
	out (0), a
	
skipReadGroup:

	exx				; swap the b register being used for readGroupLoop with that used for iterateGroups
	djnz iterateGroups
	
	nop
	nop
	nop
	nop
	nop
	nop
	
	ld a, %00000010			; send stop pulse
	out (0), a
	
	ret




write_screen_very_mini:
	ld a, $20			; inital value for LCD column to draw
	out ($10), a			; set LCD column

	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)

	ld a, $80
	out ($10), a			; set LCD row


	ld a, %00000011			; falling edge to set up the next rising edge
	out (0), a

	nop
	nop
	nop
	nop
	nop
	nop

	ld a, %00000000			; rising edge signal that triggers GPIO interrupt on microcontroller side and allows high bits to be read from it as
	out (0), a			; according to the TI wiki, a line must be high on both sides to be read as high on the calculator's side		
	
	nop				; there should be a brief delay here to give the microcontroller time to switch pinmodes in between detecting the
	nop				; rising edge we just triggered and writing to the link port
	nop
	nop
	nop
	nop
	jp getMeCloserToGod
					;jp FuckYouLikeAnAnimal
	
getMeCloserToGod:
	in a, (0)			; reads bits 0 and 1 of this byte
	and $03
	rrca
	rrca
	ld e, a
	nop
	in a, (0)			; reads bits 2 and 3 of this byte
	and $03
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 4 and 5 of this byte
	and $03
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 6 and 7 of this byte
	and $03
	or e
	rrca
	rrca
	out ($11), a			; writes the byte we just assembled to the LCD
	
	jp aVeryMiniEnd

fuckYouLikeAnAnimal:

	in a, (0)
	and $03
	ld e, a
	nop
	nop
	nop
	in a, (0)
	and $03
	ld d, a
	nop
	nop
	nop
	in a, (0)
	and $03
	ld l, a
	nop
	nop
	nop
	in a, (0)
	and $03
	ld h, a

	ld a, e
	out ($11), a

	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)

	ld a, d
	out ($11), a

	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)

	ld a, l
	out ($11), a

	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)

	ld a, h
	out ($11), a

aVeryMiniEnd:
			
	ret



write_screen_mini:
	
	ld l, $20			; inital value for LCD column to draw
	ld a, l
	
loop_column_mini:

	out ($10), a			; set LCD column

	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)

	ld a, $80
	out ($10), a			; set LCD row
	
	ld b, 26
loop_row_mini:				; LCD is in X auto-increment mode by default

	nop
	nop
	nop
	nop
	nop
	nop

	ld a, %00000011			; falling edge to set up the next rising edge
	out (0), a

	nop
	nop
	nop
	nop
	nop
	nop
	nop
	nop

	ld a, %00000000			; rising edge signal that triggers GPIO interrupt on microcontroller side and allows high bits to be read from it as
	out (0), a			; according to the TI wiki, a line must be high on both sides to be read as high on the calculator's side		
	
	nop				; there should be a brief delay here to give the microcontroller time to switch pinmodes in between detecting the
	nop				; rising edge we just triggered and writing to the link port
	nop
	nop
	nop
	nop
	nop
	nop

	
	in a, (0)			; reads bits 0 and 1 of this byte
	and $03
	rrca
	rrca
	ld e, a
	nop
	in a, (0)			; reads bits 2 and 3 of this byte
	and $03
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 4 and 5 of this byte
	and $03
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 6 and 7 of this byte
	and $03
	or e
	rrca
	rrca
	out ($11), a			; writes the byte we just assembled to the LCD
	
	djnz loop_row_mini
	
	inc l
	ld a, l
	
	ex (sp), hl			; delay between LCD writes
	ex (sp), hl
	inc (hl)
	dec (hl)
	
	cp $22				; this has been transplanted here to keep the z flag from getting clobbered by the delay code above
	
	jp nz, loop_column_mini		; column $2F is the first addressable column that does not correspond to any drawable part of the screen, exit once d=$34

	ret






write_screen:

	ld a, %00000011			; pulling line low as that is not guaranteed that the tip will be low after handshaking so we make sure that is the case here
	out (0), a

	ld a, $80
	out ($10), a			; set LCD row (only needs to be set once in this routine, will reset to $80 in between columns)

	push hl				; 39 cycles are spent here to suppliment the 21 others (for the required 60) spent in between the previous and next writes to port 10
	pop hl
	nop
	nop
	nop
	inc bc
	
	ld l, $20			; inital value for LCD column to draw
	ld a, l
	
loop_column:

	ld bc, $AA			; 10 cycles are exhausted here as 7+11+8+4+4+7+10=51 cycles out of the required 60 have already passed since the last write to port $11 

	out ($10), a			; set LCD column
	
	ld b, 64
loop_row:				; LCD is in X auto-increment mode by default

	ld a, %00000000			; rising edge signal that triggers GPIO interrupt on microcontroller side and allows high bits to be read from it as
	out (0), a			; according to the TI wiki, a line must be high on both sides to be read as high on the calculator's side		
	
	nop				; there should be a brief delay here to give the microcontroller time to switch pinmodes in between detecting the
	nop				; rising edge we just triggered and writing to the link port
	
	in a, (0)			; reads bits 0 and 1 of this byte
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 2 and 3 of this byte
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 4 and 5 of this byte
	or e
	rrca
	rrca
	ld e, a
	in a, (0)			; reads bits 6 and 7 of this byte
	or e
	out ($11), a			; writes the byte we just assembled to the LCD
	
	ld a, %00000011			; falling edge to set up the next rising edge
	out (0), a
	
	djnz loop_row
	
	inc l
	ld a, l
	cp $2c
	jp nz, loop_column		; column $2F is the first addressable column that does not correspond to any drawable part of the screen, exit once d=$34
	
	ret

getkey:
	ld a, $FD
	out (1), a
	in a, (1)
	ret

; stores the current state of the state machine that the calculator advances through over the course of a given frame
frameState: 
.db	STATE_SLOW_PREWRITE

.end

