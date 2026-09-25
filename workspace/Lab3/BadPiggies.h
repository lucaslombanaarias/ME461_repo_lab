// Exercise 4 SK + LLA: Bad Piggies theme for the buzzer on EPWM9A
// Used instead of song.h (comment out #include "song.h" when using this file)
//
// TBPRD = ((50MHz / 2) / 2) / freq
//   first /2: CLKDIV = 1 divides the 50MHz EPWM clock by 2
//   second /2: ZRO toggles the pin, so one full square wave period takes two TBPRD cycles
//
// CPU Timer 1 plays one array entry every 125ms, so one entry is an eighth note,
// two entries are a quarter note and four entries are a half note.

#define G4NOTE ((uint16_t)(((50000000/2)/2)/392.00))
#define C5NOTE ((uint16_t)(((50000000/2)/2)/523.25))
#define E5NOTE ((uint16_t)(((50000000/2)/2)/659.25))
#define G5NOTE ((uint16_t)(((50000000/2)/2)/783.99))
#define A5NOTE ((uint16_t)(((50000000/2)/2)/880.00))
#define A5SHARPNOTE ((uint16_t)(((50000000/2)/2)/932.33))
#define OFFNOTE 1 // very high frequency the buzzer can't play, so it is silent (same as song.h)

// The 19 note theme is played twice (38 notes) with a rest in between
#define SONG_LENGTH 64
uint16_t songarray[SONG_LENGTH] = {
    // first time through
    G4NOTE, C5NOTE, E5NOTE, G5NOTE, G5NOTE,         // eighth x3, quarter
    C5NOTE, E5NOTE, G5NOTE, G5NOTE,                 // eighth x2, quarter
    G4NOTE, C5NOTE, E5NOTE, G5NOTE, G5NOTE,         // eighth x3, quarter
    C5NOTE, E5NOTE, G5NOTE, G5NOTE,                 // eighth x2, quarter
    A5SHARPNOTE, A5SHARPNOTE, A5NOTE, A5NOTE,       // quarter x2
    G5NOTE, G5NOTE, E5NOTE, E5NOTE,                 // quarter x2
    C5NOTE, C5NOTE, C5NOTE, C5NOTE,                 // half
    OFFNOTE, OFFNOTE,                               // rest
    // second time through
    G4NOTE, C5NOTE, E5NOTE, G5NOTE, G5NOTE,
    C5NOTE, E5NOTE, G5NOTE, G5NOTE,
    G4NOTE, C5NOTE, E5NOTE, G5NOTE, G5NOTE,
    C5NOTE, E5NOTE, G5NOTE, G5NOTE,
    A5SHARPNOTE, A5SHARPNOTE, A5NOTE, A5NOTE,
    G5NOTE, G5NOTE, E5NOTE, E5NOTE,
    C5NOTE, C5NOTE, C5NOTE, C5NOTE,
    OFFNOTE, OFFNOTE};
