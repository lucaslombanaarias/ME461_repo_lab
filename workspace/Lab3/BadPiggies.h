// Exercise 4 SK + LLA: Bad Piggies main theme (measures 4-15 of the sheet music) for the buzzer on EPWM9A
// Used instead of song.h (comment out #include "song.h" when using this file)
//
// TBPRD = ((50MHz / 2) / 2) / freq
//   first /2: CLKDIV = 1 divides the 50MHz EPWM clock by 2
//   second /2: ZRO toggles the pin, so one full square wave period takes two TBPRD cycles
//
// Key signature is 3 flats, so every B, E and A in the melody is flat.
// CPU Timer 1 plays one array entry every 96.154ms (156 bpm, set in Lab3_main.c) and each entry is one sixteenth note:
//   sixteenth = 1 entry, eighth = 2, dotted eighth = 3, quarter = 4, half = 8
// Notes longer than a sixteenth end with one OFFNOTE entry so repeated and staccato notes sound separate.

#define D4NOTE       ((uint16_t)(((50000000/2)/2)/293.66))
#define E4FLATNOTE   ((uint16_t)(((50000000/2)/2)/311.13))
#define F4NOTE       ((uint16_t)(((50000000/2)/2)/349.23))
#define G4NOTE       ((uint16_t)(((50000000/2)/2)/392.00))
#define A4FLATNOTE   ((uint16_t)(((50000000/2)/2)/415.30))
#define B4FLATNOTE   ((uint16_t)(((50000000/2)/2)/466.16))
#define C5NOTE       ((uint16_t)(((50000000/2)/2)/523.25))
#define D5NOTE       ((uint16_t)(((50000000/2)/2)/587.33))
#define E5FLATNOTE   ((uint16_t)(((50000000/2)/2)/622.25))
#define F5NOTE       ((uint16_t)(((50000000/2)/2)/698.46))
#define G5NOTE       ((uint16_t)(((50000000/2)/2)/783.99))
#define A5FLATNOTE   ((uint16_t)(((50000000/2)/2)/830.61))
#define B5FLATNOTE   ((uint16_t)(((50000000/2)/2)/932.33))
#define C6NOTE       ((uint16_t)(((50000000/2)/2)/1046.50))
#define OFFNOTE 1 // very high frequency the buzzer can't play, so it is silent (same as song.h)

#define SONG_LENGTH 192 // 12 measures x 16 sixteenths
uint16_t songarray[SONG_LENGTH] = {
    // measure 4
    C6NOTE, C6NOTE, C6NOTE, OFFNOTE, C6NOTE, C6NOTE, OFFNOTE, B5FLATNOTE, C6NOTE, OFFNOTE, B5FLATNOTE, OFFNOTE, A5FLATNOTE, OFFNOTE, G5NOTE, OFFNOTE,
    // measure 5
    B5FLATNOTE, A5FLATNOTE, G5NOTE, F5NOTE, E5FLATNOTE, OFFNOTE, F5NOTE, OFFNOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, OFFNOTE,
    // measure 6
    B5FLATNOTE, B5FLATNOTE, B5FLATNOTE, OFFNOTE, B5FLATNOTE, B5FLATNOTE, OFFNOTE, A5FLATNOTE, G5NOTE, OFFNOTE, F5NOTE, OFFNOTE, E5FLATNOTE, OFFNOTE, F5NOTE, OFFNOTE,
    // measure 7
    G5NOTE, E5FLATNOTE, C5NOTE, E5FLATNOTE, G5NOTE, OFFNOTE, F5NOTE, OFFNOTE, E5FLATNOTE, E5FLATNOTE, E5FLATNOTE, OFFNOTE, D5NOTE, D5NOTE, D5NOTE, OFFNOTE,
    // measure 8
    C6NOTE, C6NOTE, C6NOTE, OFFNOTE, C6NOTE, C6NOTE, OFFNOTE, B5FLATNOTE, C6NOTE, OFFNOTE, B5FLATNOTE, OFFNOTE, A5FLATNOTE, OFFNOTE, G5NOTE, OFFNOTE,
    // measure 9
    B5FLATNOTE, A5FLATNOTE, G5NOTE, F5NOTE, E5FLATNOTE, OFFNOTE, F5NOTE, OFFNOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, G5NOTE, OFFNOTE,
    // measure 10
    B5FLATNOTE, B5FLATNOTE, B5FLATNOTE, OFFNOTE, B5FLATNOTE, B5FLATNOTE, OFFNOTE, A5FLATNOTE, G5NOTE, OFFNOTE, F5NOTE, OFFNOTE, E5FLATNOTE, OFFNOTE, F5NOTE, OFFNOTE,
    // measure 11
    G5NOTE, E5FLATNOTE, C5NOTE, E5FLATNOTE, G5NOTE, OFFNOTE, F5NOTE, OFFNOTE, E5FLATNOTE, E5FLATNOTE, E5FLATNOTE, OFFNOTE, D5NOTE, D5NOTE, D5NOTE, OFFNOTE,
    // measure 12
    OFFNOTE, OFFNOTE, C5NOTE, D5NOTE, E5FLATNOTE, OFFNOTE, C5NOTE, OFFNOTE, F5NOTE, OFFNOTE, E5FLATNOTE, OFFNOTE, D5NOTE, OFFNOTE, C5NOTE, OFFNOTE,
    // measure 13
    B4FLATNOTE, B4FLATNOTE, OFFNOTE, A4FLATNOTE, G4NOTE, OFFNOTE, A4FLATNOTE, OFFNOTE, B4FLATNOTE, B4FLATNOTE, B4FLATNOTE, OFFNOTE, F4NOTE, F4NOTE, F4NOTE, OFFNOTE,
    // measure 14
    OFFNOTE, OFFNOTE, D4NOTE, E4FLATNOTE, F4NOTE, OFFNOTE, D4NOTE, OFFNOTE, G4NOTE, OFFNOTE, F4NOTE, OFFNOTE, E4FLATNOTE, OFFNOTE, D4NOTE, OFFNOTE,
    // measure 15
    E4FLATNOTE, E4FLATNOTE, E4FLATNOTE, OFFNOTE, E4FLATNOTE, E4FLATNOTE, E4FLATNOTE, OFFNOTE, D4NOTE, D4NOTE, D4NOTE, D4NOTE, D4NOTE, D4NOTE, D4NOTE, OFFNOTE};
