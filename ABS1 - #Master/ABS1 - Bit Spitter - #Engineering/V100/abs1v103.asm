	ERRORLEVEL -302
;      ABB-1 AUDIO BIT BUDDY
; V1.02 IN THIS REVISION THE BIT SPITTER RELEASE
; DEBOUNCE TIME IS INCREASED FROM 32 TO 192.

; V1.03 IN THIS REVISION HAS A NEW PIC...FLASH F73

	;LIST	P=16C73A
	#INCLUDE "P16F73.INC"

;************ CPU CONTROL MACROS **********

bank0	MACRO
	BCF STATUS,5
	ENDM

bank1	MACRO
	BSF STATUS,5
	ENDM

BINIT	EQU 0X4F

;*************  BANK0  RAM *****************
	ORG 20H 	;BANK0 MEMORY 

MUX1	RES 1	;HOLDS MUX STATUS
DIS0	RES 1	;MUX DISPLAY 0
DIS1	RES 1	;MUX DISPLAY 1
SCAN0	RES 1	;STORES PB INPUTS AND HOLDS FOR DEBOUNCE
SCAN1	RES 1

dbcount 	res 1	;Debounce counter
hc4094		res 1	;Shift register output
DELAY1		RES 1	;TEMP REG FOR DELAY ROUTINES
DELAY2		RES 1	;TEMP REG FOR DELAY ROUTINES
shift_count 	res 1	;Shifting output routine
sft_reg 	res 1	;Register used in the shifting routine
cyc_cnt 	res 1	;Counter used in toggling the B channel
cyc_flg 	res 1	;Flag used in toggling the B channel
cyc_cnt1 	res 1	;extra counter in toggling the B channel
lght_cnt	res 1	;Counter used in multiplexing the lights
boff_reg	res 1	;KEeps value of CYCLE and INVERT
chng_flag	res 1	;Flag for changing level
chng_count1	res 1	;counter for changing level and frequency
chng_count2	res 1	;counter for changing level
chng_count3	res 1	;counter for changing frequency
lock_count	res 1	;counter for the lock
lock_flag	res 1	;flag for no_lock,0
;***************  RESET  ****************************
	ORG 0
RESET   CALL INIT
	GOTO MAIN

;*************	INTERRUPTS  *************************
	ORG 4H
	RETFIE

;************** INIT  ******************************

INIT
	MOVLW 	0XFF		; initialize the delay
	MOVWF 	DELAY2
	CALL 	DELAY	
	BANK1
	BCF 	OPTION_REG,7	;ENABLE PORT B WEAK PULL-UPS
	CLRF 	TRISC
	BSF 	ADCON1,PCFG2	;porta is digital i/o
	BSF 	ADCON1,PCFG1
	MOVLW 	0x3E		;Setting direction of PORTA
	MOVWF 	TRISA
	BANK0
	MOVLW	0X70		;Setting value to PORTC
	MOVWF 	PORTC
	CLRF 	PORTB		;Setting value to PORTB
	movlw 	0x82		;initial startup display
	movwf 	dis1		; 1kHz, 48 kHz, and lvl off
	movlw 	0x40		
	movwf 	dis0
	call 	lvl0		;initializing level settings
	call 	sr48		;initializing frequency settings
	movlw 0xff
	movwf chng_count1
	movlw 0x07
	movwf chng_count2
	movlw 0x01
	movwf chng_count3
	clrf	chng_flag
	bsf chng_flag,1
	bsf hc4094,1	;sr0
	bsf hc4094,3	;sr1
	bsf hc4094,5	;fo
	bsf hc4094,2	;f1
	clrf 	dbcount		;initializing debouncing count
	clrf 	scan1		;initializing debouncing registers
	clrf 	scan0
	clrf 	mux1		;initializing multplexing register
	clrf 	cyc_cnt	;initializing cycle count
	clrf 	cyc_flg		;initializing cycle flag
	clrf 	boff_reg
	clrf	lock_flag
	movlw	0x20
	movwf	lock_count
	movlw 	0x10		;initializing display light count
	movwf 	lght_cnt
	movlw 	0x07		;initializing cycle count
	movwf 	cyc_cnt1
	RETURN

;*******************************************************
; Re Initialization Subroutine	
;*******************************************************
RE_INT	BANK1
	BCF 	OPTION_REG,7	;ENABLE PORT B WEAK PULL-UPS
	CLRF 	TRISC
	BSF 	ADCON1,PCFG2	;porta is digital i/o
	BSF 	ADCON1,PCFG1
	MOVLW 	0x3E		;Setting direction of PORTA
	MOVWF 	TRISA
	BANK0
	return

;*******************************************************
;DELAY ROUNTINE : Software delay
;*******************************************************
DELVIS	
	MOVLW 0X01
	MOVWF DELAY2
	CALL DELAY
	return

;**************  MAIN  **************************************
;	sample rate			level
;	sr1   sr0   			f1	f0
;	0	0	48k		0	0	0dbfs
;	0	1	44k		0	1	-12
;	1	0	32k		1	0	-20
;	1	1	ext		1	1	off
;************************************************************
MAIN	CLRWDT
	CALL RE_INT
	CALL SCAN	; SCANNING ROUTINE
	CALL MUX	; DISPLAY ROUTINE
	CALL BOUNCE	; DEBOUNCING ROUTINE
	CALL PROCESS	; DISPLAY SETUP ROUTINE
	call chng_freq	; Change frequency after delay
	call chng_lvl	; Change level after delay
	call DELVIS	; DELAY ROUTINE
	call refresh	; SHIFT REG REFRESH ROUTINE
	CALL SFT_OUT	; SHIFT OUT ROUTINE
	call ext_lock	; EXTERNAL LOCK ROUTINE
	call ext_freq	; EXTERNAL FREQUENCY ROUTINE
	call ext_setup
	call unlock
	GOTO MAIN

;**********************************************************
; SCANNING ROUTINE : Check which buttons have been pressed
;**********************************************************
SCAN	bsf	PORTC,6	; Disable write outputs
	bsf	PORTC,5	;
	bcf	PORTC,4	; Enable read
	bank1
	movlw 0xff	; Set PORTB as inputs
	movwf TRISB
	bank0
	movf PORTB,w	; Read PORTB to see what buttons
	movwf scan0	; are pressed
	RETURN

;*************************************************************
; DISPLAY ROUTINE: Multiplex "dis0" and "dis1" to the display.
;*************************************************************
MUX	bank1
	clrf TRISB	; Set PORTB as an output.
	bank0
	clrf PORTB
	bsf PORTC,4	; Read line is high and inactive.
	btfsc mux1,7	; Testing the flag to determine which
	goto muxdis1	; which display is to be outputted.
	bcf PORTC,6	; Write line 0 is low,and active.
	bsf PORTC,5	; Write line 1 is high and inactive.
	movf dis0,w	; Outputing "dis0".
	movwf PORTB	;
	bsf mux1,7	; Reset the flag.
	btfsc mux1,2	; Second flag check to unbrighten 
	return		; certain LEDs.
	bcf PORTB,3
	bcf PORTB,5
	bcf PORTB,6
	bcf PORTB,7
	return
muxdis1	bsf PORTC,6	; Write line 0 is high and inactive.	
	bcf PORTC,5	; Write line 1 is low and active.
	movf dis1,w	; Outputtin "dis1".
	movwf PORTB
	bcf mux1,7	; Reset the flag.
	btfsc mux1,2	; Second flag check to unbrighten
	goto light	; certian LEDS
	bcf PORTB,3
	bcf PORTB,5
	bcf PORTB,6
	bcf PORTB,7
	decfsz lght_cnt	; Amount of time per cycle the bright  
	return		; LEDs are on is determined here.
	bsf mux1,2
	movlw 0x10
	movwf lght_cnt
	RETURN
light	bcf mux1,2
	return

;************************************************************
;DEBOUNCE ROUTINE: Check for valid press or release of button
;************************************************************
BOUNCE	btfsc mux1,0	; Testing for pressing or release.
	goto bounce1	; Waiting for release.
	movlw 0xFF	; Testing if button was pressed.
	subwf scan0,w	;
	btfsc STATUS,Z
	return
	movf scan0,w	; Check if is the same as last button
	subwf scan1,w	; pressed.
	btfss STATUS,Z	; Will be zero if the same.
	goto bounce2	; If not zero goto bounce2.
	incf dbcount,f	; Increment debounce counter.
	btfss dbcount,5
	return
	bsf mux1,0	; Closure detected.
	bsf mux1,1	; Go into PROCESS.
	clrf dbcount
	return
bounce2	clrf dbcount	; Restart debounce.
	movf scan0,w
	movwf scan1
	return
bounce1	movlw 0xff	; Debounce release.
	subwf scan0,w
	btfss STATUS,Z	; Will be zero if button is released.
	goto bounce3
	incf dbcount,f
	btfss dbcount,6
	return
	btfss dbcount,7
	return
	bcf mux1,0	; Enable flag for pbs.
bounce3	clrf dbcount	; Restart debounce release.
	RETURN

;************************************************************
;DISPLAY SETUP: Setup the display if a button is pressed
;************************************************************
PROCESS	btfss mux1,1	; Test if a button has been pressed.
	return
	bcf mux1,1	; Reset flag.
	btfss scan0,4	; Check if LVL button pressed.
	goto lvl
	btfss scan0,6	; Check if SRATE button pressed.
	goto srate
	btfss scan0,3	; Check is CYCLE button pressed.
	goto cycle
	btfss scan0,1	; Check is 1k button pressed.
	goto freq1000
	btfss scan0,2	; Check if INVERT button pressed.
	goto invert
	btfss scan0,0	; Check if 400 Hz button pressed.
	goto freq400
	btfss scan0,7	; Check if B OFF button pressed.
	goto b_off
	btfss scan0,5	; Check if INVALID button pressed.
	goto invalid
	RETURN
lvl	bsf hc4094,5	;fo
	bsf hc4094,2	;f1
	movlw 0xff
	movwf chng_count1
	movlw 0x07
	movwf chng_count2
	bsf chng_flag,0
	btfsc dis0,3	; Is it currently '0dbfs'.
	goto lvl0	; Yes.
	btfsc dis0,7	; Is it currently '-20'.
	goto lvl20	; Yes.
	btfsc dis0,5	; Is it currently '-12'.
	goto lvl12	; Yes.
; Must be off, next state is -20.
	bsf dis0,7	;-20
	bcf dis0,5	;-12
	bcf dis0,3	;0dbfs
	bcf dis0,6	;off
	RETURN
lvl0	bcf dis0,7	;-20
	bcf dis0,5	;-12
	bcf dis0,3	;0dbfs
	bsf dis0,6	;off
	RETURN
lvl20	bcf dis0,7	;-20
	bsf dis0,5	;-12
	bcf dis0,3	;0dbfs
	bcf dis0,6	;off
	RETURN
lvl12	bcf dis0,7	;-20
	bcf dis0,5	;-12
	bsf dis0,3	;0dbfs
	bcf dis0,6	;off
	RETURN
srate	movlw 0xff
	movwf chng_count1
	movlw 0x07
	movwf chng_count2
	movlw 0x01
	movwf chng_count3
	bsf chng_flag,1
	bcf chng_flag,0
	bsf hc4094,1	;sr0
	bsf hc4094,3	;sr1
	bsf hc4094,5	;fo
	bsf hc4094,2	;f1
	btfsc dis1,3	;is it currently 'EXT'
	goto sr48
	btfsc dis1,6	;is it currently '48'
	goto sr44	;yes
	btfsc dis1,7	;is it currently '44'
	goto sr32	;yes
	btfsc dis1,5	;is it currently '32'
	goto srext	;yes
sr48	bsf dis1,6	;48
	bcf dis1,7	;44
	bcf dis1,5	;32
	bcf dis1,3	;ext
	bcf dis1,4	;LOCK
	bcf hc4094,7	;clear ext ref enable
	bcf lock_flag,0	;clear lock flag
	movlw	0x20
	movwf	lock_count
	bsf PORTA,0
	RETURN	
sr44	bcf dis1,6	;48
	bsf dis1,7	;44
	bcf dis1,5	;32
	bcf dis1,3	;ext
	bcf dis1,4	;LOCK
	bsf PORTA,0
	RETURN	
sr32	bcf dis1,6	;48
	bcf dis1,7	;44
	bsf dis1,5	;32
	bcf dis1,3	;ext
	bcf dis1,4	;LOCK
	bsf PORTA,0
	RETURN	
srext	bcf dis1,6
	bcf dis1,7
	bcf dis1,5
	bsf dis1,3
	bcf PORTA,0
	bcf chng_flag,1
	bcf chng_flag,0
	movlw	0x20
	movwf	lock_count
	RETURN
freq1000	bsf dis1,1 ;set 1K LED
	bcf dis1,0	; unset 400 Hz LED
	RETURN
invert	btfss dis0,0	;set INVERT LED
	goto inv0
	bcf dis0,0
	bcf boff_reg,1
	RETURN
inv0	bsf dis0,0
	bsf boff_reg,1
	btfsc dis0,2
	bcf boff_reg,0
	bcf dis0,2
	RETURN
freq400	bcf dis1,1	;Set 400 Hz LED
	bsf dis1,0
	RETURN
invalid	btfss dis1,2	;Set INVALID LED
	goto val0	
	bcf dis1,2
	btfsc dis1,2
val0	bsf dis1,2
	RETURN
cycle	btfss dis0,1	;Set CYCLE LED
	goto on_cyc
	bcf dis0,1
	bcf dis0,2
	return
on_cyc 	bsf dis0,1
	bcf dis0,2
	return
b_off	btfss dis0,2	;Set B OFF LED
	goto off_b
	bcf dis0,2
	return
off_b	bsf dis0,2
	bcf dis0,0
	bcf dis0,1
	return	
;*********************************************************
; CHANGE SAMPLING RATE AFTER A DELAY
;*********************************************************
chng_freq 	btfss chng_flag,1
		return
		decfsz chng_count1
		return
		movlw 0xff
		movwf chng_count1
		decfsz chng_count3
		return
		movlw 0x07
		movwf chng_count2
		bsf chng_flag,0
		bcf chng_flag,1
		btfss dis1,6
		goto nxt_freq
		bcf hc4094,1	;sr0	48kHz
		bcf hc4094,3	;sr1
		return
nxt_freq	btfss dis1,5
		goto nxt_freq0
		bcf hc4094,1	;sr0	32kHz
		bsf hc4094,3	;sr1
		return
nxt_freq0 	btfss dis1,7
		return
		bsf hc4094,1	;sr0	44.1kHz
		bcf hc4094,3	;sr1
		return

;*********************************************************
; CHANGE LEVEL AFTER A DELAY
;*********************************************************
chng_lvl 	btfss chng_flag,0
		return
		decfsz chng_count1
		return
		movlw 0xff
		movwf chng_count1
		decfsz chng_count2
		return
		bcf chng_flag,0
		btfss dis0,3
		goto nxt_lvl
		bcf hc4094,5	;fo 	0db
		bcf hc4094,2	;f1
		return
nxt_lvl		btfss dis0,5
		goto nxt_lvl0
		bsf hc4094,5	;fo	-12db
		bcf hc4094,2	;f1
		return
nxt_lvl0 	btfss dis0,7
		return
		bcf hc4094,5	;fo	-20db
		bsf hc4094,2	;f1
		return
;*********************************************************
; SHIFT REGISTER REFRESH ROUTINE: Refreshes shift register
;*********************************************************
REFRESH	btfsc dis0,2	; Check is B OFF is active.
	goto con_ref
	btfss dis0,1	; Check if B CYCLE IS ACITVE.
	goto bcyc0
	btfss cyc_flg,0	; Check cycle flags see wether B is
	goto set_cyc	; on or off.
	bcf PORTC,7	; Turn B OFF
	goto cyc_con
set_cyc bsf PORTC,7	; Turn B ON
cyc_con decfsz cyc_cnt,1 ; The next few lines determine the 
	goto con_ref	; the period at which B will toggle 
	comf cyc_cnt,1	; on and off at.
	decfsz cyc_cnt1,1
	goto con_ref
	comf cyc_flg,1
	movlw 0x07
	movwf cyc_cnt1
	goto con_ref
bcyc0	bcf PORTC,7
;invert	
con_ref	btfss dis0,0
	goto inv1
	bsf hc4094,4
	btfss dis0,0
inv1	bcf hc4094,4
;invalid
	btfss dis1,2
	bcf hc4094,6
	btfsc dis1,2
	bsf hc4094,6
;tone	
	btfss dis1,0
	goto next_t
	bcf dis1,1
	bcf hc4094,0
next_t	btfss dis1,1
	goto turn_of
	bcf dis1,0
	bsf hc4094,0
;turn b off
turn_of	btfss dis0,2
	return
	bcf dis0,1
	bcf dis0,0
	bsf PORTC,7
	RETURN
;***********************************
sft_out	bcf PORTC,3
	bcf PORTC,1
	movf hc4094,w
	movwf sft_reg
	movlw 0x08
	movwf shift_count
shift1	bcf PORTC,2
	btfsc SFT_REG,7
	bsf PORTC,2
	bsf PORTC,1
	bsf PORTC,1
	bcf PORTC,1
	rlf SFT_REG,1
	decfsz shift_count,1
	goto shift1
	bsf PORTC,3
	bsf PORTC,3
	bcf PORTC,3
	return

;************************************************
ext_lock	btfsc PORTA,0
		return
		btfss PORTA,1
		goto lock
		btfss PORTA,3
		goto lock
		bcf dis1,4
		bsf hc4094,1	;sr0
		bsf hc4094,3	;sr1
		bsf hc4094,5	;fo
		bsf hc4094,2	;f1
		bcf hc4094,7	;clear external enable
		bcf dis1,6	;48
		bcf dis1,7	;44
		bcf dis1,5	;32
		decfsz lock_count,1
		return
		movlw	0x40
		movwf lock_count
		bsf PORTA,0
		bsf lock_flag,0
		return
lock		btfsc dis1,4
		return
		bsf hc4094,7	;Set external enable
		bsf dis1,4
		bsf chng_flag,0
		movlw 0xff
		movwf chng_count1
		movlw 0x07
		movwf chng_count2
		movlw 0x01
		movwf chng_count3
		return
		
;*************************************************
unlock		btfss	lock_flag,0
		return
		decfsz	lock_count,1
		return
		bcf	lock_flag,0
		movlw	0x20
		movwf	lock_count
		bcf	PORTA,0
		return

;*************************************************
ext_freq	btfsc PORTA,0
		return
		btfss dis1,4
		return
		btfsc PORTA,2
		goto next_freq1
		btfsc PORTA,5
		goto next_freq2
		btfss PORTA,4
		goto out_range
ext48		bsf dis1,6	;48
		bcf dis1,7	;44
		bcf dis1,5	;32
		bcf hc4094,1	;sr0
		bcf hc4094,3	;sr1
		RETURN	
next_freq1	btfsc PORTA,5
		goto next_freq3
		btfss PORTA,4
		goto ext48
ext44		bcf dis1,6	;48
		bsf dis1,7	;44
		bcf dis1,5	;32
		bsf hc4094,1	;sr0
		bcf hc4094,3	;sr1
		RETURN
next_freq2	btfss PORTA,4
		goto ext44
ext32		bcf dis1,6	;48
		bcf dis1,7	;44
		bsf dis1,5	;32
		bcf hc4094,1	;sr0
		bsf hc4094,3	;sr1
		RETURN
next_freq3	btfss PORTA,4
		goto ext44
		goto ext32
		return
out_range	bcf dis1,6	;48
		bcf dis1,7	;44
		bcf dis1,5	;32
		bsf hc4094,1	;sr0
		bcf hc4094,3	;sr1
		RETURN

ext_setup	btfsc PORTA,0
		return
		bsf PORTC,0
		nop
		nop
		bcf PORTC,0
		return

;****************  DELAY ROUTINE *****************************
; INIT DELAY 2 BEFORE ENTERING
; DELAY=:: DELAY1(255*1/1.53MHZ*2 * DELAY2)
; DELAY2 = 15 FOR RELAY PULSE(5mS)
; DELAY2 = 255 4 TIMES FOR VISIBLE DELAY 
DELAY
	MOVLW 0X35
DEL1	MOVWF DELAY1
DEC1	CLRWDT
	DECFSZ DELAY1,F
	GOTO DEC1
	DECFSZ DELAY2,F
	GOTO DEL1
	RETURN
	END
