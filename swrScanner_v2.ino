// Arduino SWR Scanner v2 — SQ9ATK 2019/2026
// AD9850 DDS + ILI9341 (Ucglib, SW SPI) + mostek z detektorami na A0 (REF) / A1 (FWD)
//
// Przyciski: krótki PRAWY/LEWY = przesuw osi X w prawo/lewo,
//            długi PRAWY = przybliż, długi LEWY = oddal (z powtarzaniem), OBA = całe pasmo.
//            OBA trzymane przy włączaniu zasilania = kalibracja rezystorami (wynik w EEPROM).
//            PRAWY trzymany przy włączaniu = zmiana kolorów co 1 s: czarne tło, białe, oscyloskop (zapamiętane).



#include <avr/eeprom.h>
#include <SPI.h>
#include <Ucglib.h>

// Arduino IDE wstawia prototypy funkcji przed pierwszą z nich – te typy muszą być znane wcześniej
struct Btn;
struct Dip;
struct Label;

// ============================================================ konfiguracja
const uint8_t PIN_LEFT  = 2;           // zamień, jeśli strony są odwrotnie
const uint8_t PIN_RIGHT = 3;

const double DDS_FRQ_MIN = 0.5;        // MHz
const double DDS_FRQ_MAX = 32.0;       // MHz
const double DDS_CLOCK   = 125.0;      // MHz

const uint8_t ADC_OVS    = 16;         // próbek na kanał (oversampling)
const uint8_t ADC_SETTLE = 80;         // odrzucone konwersje po zmianie f (~4,2 ms) – detektor REF ma stałą ~1 ms
const float   ZERO_REF   = 2.8;        // odczyt detektorów przy uśpionym DDS (średnia z pomiarów)
const float   ZERO_FWD   = 2.7;

// ============================================================ wyświetlacz i geometria
// Ucglib rysuje, ale bajty wysyłamy sami: piny znane przy kompilacji = sbi/cbi (2 takty, bez
// wyłączania przerwań) zamiast szukania portu przy każdym bicie.
#define LCD_SLOW 0                                     // 1 = wolny zegar, gdy na ekranie są śmieci (długie przewody)
#if LCD_SLOW
#define LCD_SETUP    __builtin_avr_delay_cycles(6)     // dane ustalone przed zboczem zegara
#define LCD_HOLD     __builtin_avr_delay_cycles(6)
#else
#define LCD_SETUP    __asm__ __volatile__("nop")
#define LCD_HOLD
#endif
#define LCD_SCLK_1   PORTB |= _BV(0)                   // D8
#define LCD_SCLK_0   PORTB &= ~_BV(0)
#define LCD_DATA_1   PORTD |= _BV(7)                   // D7
#define LCD_DATA_0   PORTD &= ~_BV(7)
const uint8_t LCD_CD = 6, LCD_CS = 5, LCD_RST = 4;     // PORTD: numer pinu = numer bitu
const uint8_t CHAR_W = 6, CHAR_H = 12;                 // pole znaku: od y-10 do y+1

#define LCD_BIT(n) LCD_DATA_0; if (v & _BV(n)) LCD_DATA_1; LCD_SETUP; LCD_SCLK_1; LCD_HOLD; LCD_SCLK_0
void __attribute__((noinline)) lcdByte(uint8_t v) {
    LCD_BIT(7); LCD_BIT(6); LCD_BIT(5); LCD_BIT(4); LCD_BIT(3); LCD_BIT(2); LCD_BIT(1); LCD_BIT(0);
}

#define LCD_CLK  LCD_SCLK_1; LCD_HOLD; LCD_SCLK_0; LCD_HOLD
#define LCD_CLK8 LCD_CLK; LCD_CLK; LCD_CLK; LCD_CLK; LCD_CLK; LCD_CLK; LCD_CLK; LCD_CLK
void __attribute__((noinline)) lcdBlack(uint16_t n) {  // n czarnych pikseli: same zera, rusza się tylko zegar
    LCD_DATA_0;
    while (n--) { LCD_CLK8; LCD_CLK8; LCD_CLK8; }
}

inline void lcdPin(uint8_t bit, bool v) { if (v) PORTD |= _BV(bit); else PORTD &= ~_BV(bit); }

int16_t lcdCom(ucg_t *, int16_t msg, uint16_t arg, uint8_t *data) {
    switch (msg) {
        case UCG_COM_MSG_POWER_UP:
            PORTD |= _BV(LCD_CD) | _BV(LCD_CS) | _BV(LCD_RST);
            LCD_SCLK_0;
            DDRB |= _BV(0);
            DDRD |= _BV(7) | _BV(LCD_CD) | _BV(LCD_CS) | _BV(LCD_RST);
            break;
        case UCG_COM_MSG_DELAY:             delayMicroseconds(arg); break;
        case UCG_COM_MSG_CHANGE_RESET_LINE: lcdPin(LCD_RST, arg); break;
        case UCG_COM_MSG_CHANGE_CS_LINE:    lcdPin(LCD_CS, arg); break;
        case UCG_COM_MSG_CHANGE_CD_LINE:    lcdPin(LCD_CD, arg); break;
        case UCG_COM_MSG_SEND_BYTE:         lcdByte(arg); break;
        case UCG_COM_MSG_REPEAT_3_BYTES:               // piksele w jednym kolorze
            if (!(data[0] | data[1] | data[2])) lcdBlack(arg);
            else while (arg--) { lcdByte(data[0]); lcdByte(data[1]); lcdByte(data[2]); }
            break;
    }                                                  // pozostałych komunikatów rysowanie linii nie używa
    return 1;
}

// Znak: biblioteka "rysuje" go do mapy bitowej, potem idzie na ekran razem z tłem, jednym oknem.
// Współrzędne ekranu bez obrotu: x' = 239 - y, y' = x.
uint16_t _glyph[CHAR_W];
int16_t  _glyphX, _glyphY;
bool     _capture = false;

ucg_int_t lcdDev(ucg_t *ucg, ucg_int_t msg, void *data) {
    if (!_capture || msg != UCG_MSG_DRAW_L90FX) return ucg_dev_ili9341_18x240x320(ucg, msg, data);
    int16_t x = ucg->arg.pixel.pos.x - _glyphX, y = ucg->arg.pixel.pos.y - _glyphY;
    for (ucg_int_t n = ucg->arg.len; n > 0; n--) {
        if (x >= 0 && x < CHAR_H && y >= 0 && y < CHAR_W) _glyph[y] |= 1 << x;
        switch (ucg->arg.dir) { case 0: x++; break; case 1: y++; break; case 2: x--; break; default: y--; }
    }
    return 1;
}

// Schematy kolorów. Tło zawsze wysyłamy czarne (same zera = szybkie lcdBlack). Białe tło robi sam
// ekran, odwracając kolory, dlatego wiersz TH_LIGHT zawiera kolory odwrócone (255 - kolor widoczny).
enum { TH_DARK, TH_LIGHT, TH_SCOPE, THEMES };
enum { C_TEXT, C_TRACE, C_GRID, C_RED, ROLES };
const uint8_t PALETTE[THEMES][ROLES][3] PROGMEM = {
    // napisy            wykres, wartości   siatka             rezonanse, kropka
    { { 255, 255, 255 }, { 255, 255,   0 }, {   0, 200,   0 }, { 255,   0,   0 } },
    { { 255, 255, 255 }, { 255, 125, 255 }, {  85,  40,  85 }, {   0, 255, 255 } },
    { { 150, 200, 150 }, {  90, 255,  90 }, {   0,  90,   0 }, { 255,   0,   0 } },
};
uint8_t *const EE_THEME = (uint8_t *)32;               // EEPROM: numer schematu (0-19 zajmuje kalibracja)
uint8_t _theme = TH_DARK;

uint8_t pal(uint8_t role, uint8_t rgb) { return pgm_read_byte(&PALETTE[_theme][role][rgb]); }

class FastLCD : public Ucglib {
    void cmd(uint8_t c) { ucg_com_SetCDLineStatus(&ucg, 0); lcdByte(c); ucg_com_SetCDLineStatus(&ucg, 1); }
    void range(uint8_t c, uint16_t a, uint16_t b) { cmd(c); lcdByte(a >> 8); lcdByte(a); lcdByte(b >> 8); lcdByte(b); }
  public:
    FastLCD() : Ucglib(lcdDev, ucg_ext_ili9341_18) {}
    void begin(uint8_t fontMode) { ucg_Init(&ucg, dev_cb, ext_cb, lcdCom); ucg_SetFontMode(&ucg, fontMode); }

    void invert(bool on) {                             // sprzętowe odwrócenie kolorów w ILI9341
        ucg_com_SetCSLineStatus(&ucg, 0);
        cmd(on ? 0x21 : 0x20);
        ucg_com_SetCSLineStatus(&ucg, 1);
    }

    void drawChar(int x, int y, char c, bool value) {  // y = linia bazowa; value = kolor wartości, inaczej napisu
        memset(_glyph, 0, sizeof(_glyph));
        _glyphX = 238 - y; _glyphY = x;
        _capture = true;
        drawGlyph(x, y, 0, c);
        _capture = false;

        uint8_t role = value ? C_TRACE : C_TEXT, cr = pal(role, 0), cg = pal(role, 1), cb = pal(role, 2);
        ucg_com_SetCSLineStatus(&ucg, 0);
        cmd(0x36); lcdByte(0x08);                      // kierunek zapisu jak w Ucglib
        range(0x2A, _glyphX, _glyphX + CHAR_H - 1);
        range(0x2B, x, x + CHAR_W - 1);
        cmd(0x2C);
        for (uint8_t r = 0; r < CHAR_W; r++)
            for (uint16_t m = 1; m < 1U << CHAR_H; m <<= 1) {
                if (_glyph[r] & m) { lcdByte(cr); lcdByte(cg); lcdByte(cb); }
                else lcdBlack(1);
            }
        ucg_com_SetCSLineStatus(&ucg, 1);
    }
};
FastLCD LCD;

void setTheme(uint8_t th) { _theme = th; LCD.invert(th == TH_LIGHT); }
void color(uint8_t role)  { LCD.setColor(pal(role, 0), pal(role, 1), pal(role, 2)); }

const int GRID_X_MIN = 22, GRID_X_MAX = 298;
const int GRID_Y_MIN = 27, GRID_Y_MAX = 225;
const int GRID_WIDTH  = GRID_X_MAX - GRID_X_MIN;     // 276
const int GRID_HEIGHT = GRID_Y_MAX - GRID_Y_MIN;     // 198
const int Y_PER_SWR   = GRID_HEIGHT / 9;             // 22 px na 1.0 SWR

const uint8_t X_RASTER = 3;
const uint8_t STEPS    = GRID_WIDTH / X_RASTER + 1;  // 93 punkty → 92 odcinki; (STEPS-1)/4 = 23
const int     COLS     = (STEPS - 1) * X_RASTER;     // 276 kolumn

const int Y_SWR2 = GRID_Y_MAX - Y_PER_SWR * 1;
const int Y_SWR3 = GRID_Y_MAX - Y_PER_SWR * 2;
const int Y_SWR5 = GRID_Y_MAX - Y_PER_SWR * 4;
const int Y_SWR8 = GRID_Y_MAX - Y_PER_SWR * 7;
const int X1_MID = GRID_X_MIN + GRID_WIDTH / 4;
const int X2_MID = GRID_X_MIN + GRID_WIDTH / 2;
const int X3_MID = GRID_X_MIN + GRID_WIDTH * 3 / 4;

const int HDR_Y   = 10;                // linia nagłówka
const int LABEL_Y = GRID_Y_MAX + 13;   // podziałka częstotliwości

// ============================================================ dane
uint16_t _swrArr[STEPS];               // SWR x100, 0 = brak danych
uint16_t _tmpArr[STEPS];               // bufor: remap + wygładzanie
uint8_t  _colTop[COLS], _colBot[COLS]; // co jest teraz narysowane w każdej kolumnie (0 = nic)

// ============================================================ widok (zoom / przesuw)
const float   ZOOM_SPANS[] = { 31.5, 20, 10, 5, 2, 1, 0.5, 0.2, 0.1 };
const uint8_t ZOOM_LEVELS  = sizeof(ZOOM_SPANS) / sizeof(ZOOM_SPANS[0]);

uint8_t _zoom   = 0;
double  _center = (DDS_FRQ_MIN + DDS_FRQ_MAX) / 2;
double  _frqStart, _frqStop, _frqStep;

void applyView() {
    double half = ZOOM_SPANS[_zoom] / 2;
    if (_center - half < DDS_FRQ_MIN) _center = DDS_FRQ_MIN + half;
    if (_center + half > DDS_FRQ_MAX) _center = DDS_FRQ_MAX - half;
    _frqStart = _center - half;
    _frqStop  = _center + half;
    _frqStep  = (_frqStop - _frqStart) / (STEPS - 1);
}

// ============================================================ przyciski
const uint8_t  DEBOUNCE_MS = 25;
const uint16_t LONG_MS     = 450;
const uint16_t REPEAT_MS   = 500;

// Próbkowanie w przerwaniu co ~1 ms – rysowanie (nagłówek to ponad 1 s) nie gubi kliknięć.
struct Btn { bool pressed, longFired; uint8_t cnt; uint16_t held; };
volatile Btn btnL, btnR;
volatile bool   _chord = false, _uiFull = false;       // zdarzenia czekające na pollUI()
volatile int8_t _uiZoom = 0, _uiPan = 0;

void btnTick(volatile Btn &b, bool r, int8_t dir) {
    if (r == b.pressed) b.cnt = 0;
    else if (++b.cnt >= DEBOUNCE_MS) {
        b.cnt = 0; b.pressed = r;
        if (r) { b.held = 0; b.longFired = false; }
        else if (!b.longFired) _uiPan += dir;          // krótkie – przy puszczeniu
    }
    if (b.pressed && !b.longFired && ++b.held >= LONG_MS) { b.longFired = true; _uiZoom = dir; }
}

ISR(TIMER0_COMPA_vect) {                               // timer od millis(), drugie przerwanie
    btnTick(btnL, !digitalRead(PIN_LEFT), -1);
    btnTick(btnR, !digitalRead(PIN_RIGHT), 1);
    if (btnL.pressed && btnR.pressed) {
        if (!_chord) { _uiFull = true; _uiZoom = _uiPan = 0; }
        _chord = btnL.longFired = btnR.longFired = true;
    } else if (!btnL.pressed && !btnR.pressed) _chord = false;
}

inline bool uiPending() { return _uiZoom || _uiPan || _uiFull; }

// true = widok się zmienił
bool pollUI() {
    static uint32_t tZoom = 0;
    uint32_t now = millis();
    noInterrupts();
    int8_t z = _uiZoom, p = _uiPan;
    bool full = _uiFull;
    _uiZoom = _uiPan = 0; _uiFull = false;
    // powtarzanie liczone tutaj, a nie w przerwaniu: po puszczeniu nie ma zaległych kroków
    if (!z && !_chord && now - tZoom >= REPEAT_MS)
        z = (btnR.pressed && btnR.longFired) - (btnL.pressed && btnL.longFired);
    interrupts();

    if (full) {
        _zoom = 0; _center = (DDS_FRQ_MIN + DDS_FRQ_MAX) / 2;
        applyView();
        return true;
    }
    if (!z && !p) return false;
    if (z) tZoom = now;

    uint8_t oldZoom = _zoom;
    double  oldStart = _frqStart;
    _center += p * ZOOM_SPANS[_zoom] / 4;
    _zoom = constrain(_zoom + z, 0, ZOOM_LEVELS - 1);
    applyView();
    return _zoom != oldZoom || _frqStart != oldStart;  // false = oparte o brzeg
}

// ============================================================ DDS AD9850 (PORTB, D9–D12)
#define DDS_RESET _BV(1)   // D9
#define DDS_SDAT  _BV(2)   // D10
#define DDS_FQUD  _BV(3)   // D11
#define DDS_SCLK  _BV(4)   // D12

inline uint32_t frqToWord(double mhz) { return (uint32_t)(mhz * (4294967296.0 / DDS_CLOCK)); }

void DDS_init() {
    DDRB  |= DDS_RESET | DDS_SDAT | DDS_FQUD | DDS_SCLK;
    PORTB |= DDS_RESET; delay(1); PORTB &= ~DDS_RESET;
    PORTB |= DDS_SCLK;  PORTB &= ~DDS_SCLK;
    PORTB |= DDS_FQUD;  PORTB &= ~DDS_FQUD;          // tryb szeregowy
}

void DDS_setWord(uint32_t w) {
    for (uint8_t b = 0; b < 40; b++, w >>= 1) {      // 32 bity słowa + 8 bitów kontrolnych = 0
        if (w & 1) PORTB |= DDS_SDAT; else PORTB &= ~DDS_SDAT;
        PORTB |= DDS_SCLK; PORTB &= ~DDS_SCLK;
    }
    PORTB |= DDS_FQUD; PORTB &= ~DDS_FQUD;
}

// ============================================================ ADC w tle (przerwanie)
volatile uint16_t adcSum[2];
volatile uint8_t  adcN, adcCh, adcSkip;

void adcStart() {
    adcSum[0] = adcSum[1] = 0; adcN = 0; adcCh = 0; adcSkip = ADC_SETTLE;
    ADMUX  = _BV(REFS1) | _BV(REFS0) | 0;                                   // 1.1 V, A0 = REF
    ADCSRA = _BV(ADEN) | _BV(ADSC) | _BV(ADIE) | _BV(ADPS2) | _BV(ADPS1);   // /64 → 52 µs
}
inline bool adcDone() { return adcCh == 2; }

ISR(ADC_vect) {
    uint16_t v = ADC;
    if (adcSkip) adcSkip--;
    else {
        adcSum[adcCh] += v;
        if (++adcN == ADC_OVS) {
            adcN = 0;
            if (++adcCh == 2) return;
            ADMUX = (ADMUX & 0xF0) | 1;                                     // A1 = FWD
            adcSkip = 1;
        }
    }
    ADCSRA |= _BV(ADSC);
}

// ============================================================ SWR
// Kalibracja z pomiarów rezystorów 25-400 Ω (folder kalibracja/). Liczba z mostka:
// x = 20000 * REF / FWD / poziom(f). Poziom sygnału spada z częstotliwością o 0,70 % na MHz,
// tak samo dla każdego rezystora. NIE dzielić przez FWD^2: na długim kablu FWD zmienia się
// prawie 3x z samą fazą i kwadrat robi z tego fałszywe doliny SWR.
// Poniżej SWR ~1,5 detektor REF prawie nie przewodzi: 50 i 75 Ω są nierozróżnialne.
// Dlatego 75 Ω NIE jest punktem tabeli (robiło schodek 1,5 -> 1 na wykresie): od 50 Ω do
// pierwszego pewnego pomiaru (86 Ω = 1,72) idzie prosta, a jej środek wylicza smoothLow().
const float    LEVEL_SLOPE = 0.0070;                   // spadek poziomu na MHz
const uint16_t CAL_X[]   PROGMEM = { 140, 630, 1120, 2075, 5955, 8345, 10525, 13890, 15170 };
const uint16_t CAL_SWR[] PROGMEM = { 100, 136,  172,  200,  300,  400,   500,   800,  1000 };
const uint8_t  CAL_N = sizeof(CAL_X) / sizeof(CAL_X[0]);

uint16_t _calX[CAL_N];                                 // tabela w użyciu: fabryczna albo z EEPROM

float calcX(float mhz) {                               // liczba z mostka, < 0 = brak sygnału
    float ref = adcSum[0] / (float)ADC_OVS - ZERO_REF;
    float fwd = adcSum[1] / (float)ADC_OVS - ZERO_FWD;
    if (fwd < 5) return -1;                            // brak sygnału ≠ idealne dopasowanie
    return max(0.0f, 20000 * ref / (fwd * (1 - LEVEL_SLOPE * (mhz - 0.5f))));
}

uint16_t xToSWR(float x) {                             // SWR x100
    if (x < 0) return 1000;
    uint16_t x0 = _calX[0], s0 = pgm_read_word(&CAL_SWR[0]);
    if (x <= x0) return s0;
    for (uint8_t k = 1; k < CAL_N; k++) {              // prosta między punktami tabeli
        uint16_t x1 = _calX[k], s1 = pgm_read_word(&CAL_SWR[k]);
        if (x < x1) return s0 + (x - x0) * (s1 - s0) / (x1 - x0) + 0.5;
        x0 = x1; s0 = s1;
    }
    return 1000;
}

uint16_t calcSWR(float mhz) { return xToSWR(calcX(mhz)); }

// ============================================================ rysowanie różnicowe
inline uint8_t swrToY(uint16_t s) {
    int y = GRID_Y_MAX - ((int32_t)(s - 100) * Y_PER_SWR + 50) / 100;   // +50 = zaokrąglenie
    if (y <= GRID_Y_MIN)    y = GRID_Y_MIN + 1;
    if (y >= GRID_Y_MAX - 1) y = GRID_Y_MAX - 2;       // ramka jest w wierszu GRID_Y_MAX - 1, wykres tuż nad nią
    return y;
}

inline bool isVGrid(int px) { return px == X1_MID || px == X2_MID || px == X3_MID; }

void eraseV(int px, int y0, int y1) {                  // zamaż z odtworzeniem siatki
    if (y1 < y0) return;
    bool vg = isVGrid(px);
    if (vg) color(C_GRID); else LCD.setColor(0, 0, 0);
    LCD.drawVLine(px, y0, y1 - y0 + 1);
    if (vg) return;
    color(C_GRID);
    if (Y_SWR2 >= y0 && Y_SWR2 <= y1) LCD.drawPixel(px, Y_SWR2);
    if (Y_SWR3 >= y0 && Y_SWR3 <= y1) LCD.drawPixel(px, Y_SWR3);
    if (Y_SWR5 >= y0 && Y_SWR5 <= y1) LCD.drawPixel(px, Y_SWR5);
    if (Y_SWR8 >= y0 && Y_SWR8 <= y1) LCD.drawPixel(px, Y_SWR8);
}

void drawColumn(int c, uint8_t top, uint8_t bot) {     // top = 0 → pusta kolumna
    uint8_t oT = _colTop[c], oB = _colBot[c];
    if (top == oT && bot == oB) return;                // bez zmian → zero transferu
    int px = GRID_X_MIN + c;
    if (px <= GRID_X_MIN || px >= GRID_X_MAX - 1) return;   // ramka

    if (oT) {                                          // zamaż to, czego nie ma w nowym
        if (!top) eraseV(px, oT, oB);
        else { eraseV(px, oT, min((int)oB, top - 1)); eraseV(px, max((int)oT, bot + 1), oB); }
    }
    if (top) {                                         // dorysuj to, czego nie było
        color(C_TRACE);
        if (!oT) LCD.drawVLine(px, top, bot - top + 1);
        else {
            int a = top, b = min((int)bot, oT - 1);
            if (b >= a) LCD.drawVLine(px, a, b - a + 1);
            a = max((int)top, oB + 1); b = bot;
            if (b >= a) LCD.drawVLine(px, a, b - a + 1);
        }
    }
    _colTop[c] = top; _colBot[c] = bot;
}

void drawSegment(uint8_t i) {                          // odcinek punkt i-1 → i
    uint16_t s0 = _swrArr[i - 1], s1 = _swrArr[i];
    int base = (i - 1) * X_RASTER;
    if (!s0 || !s1) { for (uint8_t k = 0; k < X_RASTER; k++) drawColumn(base + k, 0, 0); return; }
    int y0 = swrToY(s0), y1 = swrToY(s1);
    for (uint8_t k = 0; k < X_RASTER; k++) {
        int ya = y0 + (y1 - y0) * k / X_RASTER;
        int yb = y0 + (y1 - y0) * (k + 1) / X_RASTER;
        drawColumn(base + k, min(ya, yb), max(ya, yb));
    }
}

void drawTrace() { for (uint8_t i = 1; i < STEPS; i++) drawSegment(i); }

// ============================================================ tekst
// Każde pole pamięta, co jest na ekranie: rysowane są tylko zmienione znaki. Dzięki temu
// rysowanie można przerwać w dowolnym miejscu – brakujące znaki dokończy następny skan.
const uint8_t HDR_COLS = 53, AXIS_W = 6;
char _hdrTxt[HDR_COLS], _axisTxt[5][AXIS_W];

void putText(char *shown, int x, int y, const char *s, bool yellow) {
    for (; *s; s++, shown++, x += CHAR_W) {
        if (*s == *shown) continue;
        if (uiPending()) return;
        LCD.drawChar(x, y, *s, yellow);
        *shown = *s;
    }
}

void hdrText(uint8_t col, const char *s, bool yellow) { putText(_hdrTxt + col, 2 + col * CHAR_W, HDR_Y, s, yellow); }

void hdrNum(uint8_t col, double v, int8_t width, uint8_t prec) {
    char buf[12];
    dtostrf(v, width, prec, buf);
    hdrText(col, buf, true);
}

void drawGrid() {
    color(C_GRID);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR2, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR3, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR5, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR8, GRID_WIDTH - 2);
    LCD.drawVLine(X1_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    LCD.drawVLine(X2_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    LCD.drawVLine(X3_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    color(C_TEXT);
    LCD.drawRFrame(GRID_X_MIN, GRID_Y_MIN, GRID_WIDTH, GRID_HEIGHT, 1);
}

void printStaticLabels() {
    color(C_TEXT);
    LCD.setPrintPos(GRID_X_MIN - 21, GRID_Y_MIN + 11); LCD.print(F("SWR"));
    LCD.setPrintPos(GRID_X_MIN - 9, Y_SWR8 + 4);      LCD.print('8');
    LCD.setPrintPos(GRID_X_MIN - 9, Y_SWR5 + 4);      LCD.print('5');
    LCD.setPrintPos(GRID_X_MIN - 9, Y_SWR3 + 4);      LCD.print('3');
    LCD.setPrintPos(GRID_X_MIN - 9, Y_SWR2 + 4);      LCD.print('2');
    LCD.setPrintPos(GRID_X_MIN - 9, GRID_Y_MAX - 1);  LCD.print('1');
    // przy R > 50 Ω (SWR nie odróżnia 25 Ω od 100 Ω)
    LCD.setPrintPos(GRID_X_MAX + 4, GRID_Y_MIN + 11);  LCD.print(F("R>"));
    LCD.setPrintPos(GRID_X_MAX + 4, Y_SWR8 + 4);      LCD.print(F("400"));
    LCD.setPrintPos(GRID_X_MAX + 4, Y_SWR5 + 4);      LCD.print(F("250"));
    LCD.setPrintPos(GRID_X_MAX + 4, Y_SWR3 + 4);      LCD.print(F("150"));
    LCD.setPrintPos(GRID_X_MAX + 4, Y_SWR2 + 4);      LCD.print(F("100"));
    LCD.setPrintPos(GRID_X_MAX + 4, GRID_Y_MAX - 1);  LCD.print(F("50"));
}

void printFreqScale() {                                // podziałka pod wykresem
    for (uint8_t k = 0; k <= 4; k++) {
        char buf[12];
        dtostrf(_frqStart + (_frqStop - _frqStart) * k / 4, AXIS_W, 2, buf);
        putText(_axisTxt[k], constrain(GRID_X_MIN + GRID_WIDTH * k / 4 - 18, 0, 320 - 36), LABEL_Y, buf, false);
    }
}

// górna linia (etykiety białe, wartości żółte), ZOOM:0 = całe pasmo:
// ZOOM:6  SPAN:14.00-14.50 MHz  SHIFT_STEP:125.00 kHz
void printView() {
    double shift = ZOOM_SPANS[_zoom] / 4;              // o tyle przesuwa krótkie kliknięcie (MHz)
    bool   mhz   = shift >= 1;
    hdrText(0, "ZOOM:", false);        hdrNum(5, _zoom, 1, 0);
    hdrText(8, "SPAN:", false);        hdrNum(13, _frqStart, 5, 2);
    hdrText(18, "-", false);           hdrNum(19, _frqStop, -5, 2);   // -5 = do lewej, przy kresce
    hdrText(25, "MHz", false);
    hdrText(30, "SHIFT_STEP:", false);
    if (_zoom == 0) { hdrText(41, "   ---", true); hdrText(48, "   ", false); }   // całe pasmo – nie ma dokąd przesuwać
    else {
        hdrNum(41, mhz ? shift : shift * 1000, 6, 2);
        hdrText(48, mhz ? "MHz" : "kHz", false);
    }
}

// ============================================================ rezonanse (prominencja)
const uint8_t  MAX_DIPS     = 6;
const uint16_t DIP_MAX_SWR  = 500;
const uint16_t DIP_MIN_PROM = 30;
const uint8_t  DIP_MIN_DIST = 11;     // kroki ≈ 33 px – szerokość etykiety

struct Dip { uint8_t idx; int8_t frac; uint16_t swr, prom; };
Dip _dips[MAX_DIPS];

void median3(const uint16_t *in, uint16_t *out, uint8_t n) {
    out[0] = in[0]; out[n - 1] = in[n - 1];
    for (uint8_t i = 1; i < n - 1; i++) {
        uint16_t a = in[i - 1], b = in[i], c = in[i + 1];
        out[i] = (a > b) ? ((b > c) ? b : (a > c ? c : a)) : ((a > c) ? a : (b > c ? c : b));
    }
}

uint16_t prominence(const uint16_t *s, uint8_t n, uint8_t i) {
    uint16_t v = s[i], lMax = v, rMax = v;
    for (int16_t j = (int16_t)i - 1; j >= 0 && s[j] >= v; j--) if (s[j] > lMax) lMax = s[j];
    for (uint8_t j = i + 1; j < n && s[j] >= v; j++)           if (s[j] > rMax) rMax = s[j];
    return (lMax < rMax ? lMax : rMax) - v;
}

int8_t parabolicFrac(const uint16_t *s, uint8_t n, uint8_t i) {
    if (i == 0 || i == n - 1) return 0;
    int32_t a = s[i - 1], b = s[i], c = s[i + 1], den = a - 2 * b + c;
    if (den <= 0) return 0;
    int32_t f = 50 * (a - c) / den;
    return f > 50 ? 50 : (f < -50 ? -50 : (int8_t)f);
}

uint8_t findDips(const uint16_t *raw, uint16_t *tmp, uint8_t n, Dip *out, bool smooth) {
    const uint16_t *s = raw;
    if (smooth) { median3(raw, tmp, n); s = tmp; }
    uint8_t cnt = 0;
    for (uint8_t i = 0; i < n; i++) {
        if (i > 0 && s[i - 1] <= s[i]) continue;
        uint8_t e = i;
        while (e + 1 < n && s[e + 1] == s[i]) e++;
        if (e + 1 < n && s[e + 1] < s[i]) { i = e; continue; }
        if (i == 0 || e == n - 1) { i = e; continue; }   // dno na brzegu widoku = niepotwierdzone minimum
        uint8_t c = (i + e) / 2;
        if (s[c] && s[c] <= DIP_MAX_SWR) {
            uint16_t p = prominence(s, n, c);
            if (p >= DIP_MIN_PROM) {
                Dip d = { c, (i == e) ? parabolicFrac(raw, n, c) : (int8_t)0, s[c], p };
                bool keep = true;
                for (uint8_t k = 0; k < cnt; k++) {
                    uint8_t dist = c > out[k].idx ? c - out[k].idx : out[k].idx - c;
                    if (dist < DIP_MIN_DIST) { if (p > out[k].prom) out[k] = d; keep = false; break; }
                }
                if (keep) {
                    if (cnt < MAX_DIPS) out[cnt++] = d;
                    else {
                        uint8_t w = 0;
                        for (uint8_t k = 1; k < cnt; k++) if (out[k].prom < out[w].prom) w = k;
                        if (p > out[w].prom) out[w] = d;
                    }
                }
            }
        }
        i = e;
    }
    return cnt;
}

struct Label { int16_t x; uint8_t w; char txt[7]; };   // x = kreska rezonansu; txt pusty = wolne miejsce
Label _labels[MAX_DIPS];

inline int labelX(const Label &l) { return constrain(l.x - l.w / 2, 0, 320 - l.w); }

void eraseLabel(Label &l) {
    if (!l.txt[0]) return;
    LCD.setColor(0, 0, 0);
    LCD.drawBox(labelX(l), GRID_Y_MIN - 11, l.w, 8);
    LCD.drawVLine(l.x, GRID_Y_MIN - 3, 3);
    l.txt[0] = 0;
}

void eraseLabels() { for (uint8_t k = 0; k < MAX_DIPS; k++) eraseLabel(_labels[k]); }

void markResonances() {
    if (uiPending()) return;
    uint8_t n = findDips(_swrArr, _tmpArr, STEPS, _dips, _zoom > 0);
    bool fine = (_frqStop - _frqStart) < 5;
    Label want[MAX_DIPS];
    for (uint8_t k = 0; k < n; k++) {
        want[k].x = GRID_X_MIN + _dips[k].idx * X_RASTER + _dips[k].frac * X_RASTER / 100;
        want[k].w = fine ? 30 : 25;
        dtostrf(_frqStart + (_dips[k].idx + _dips[k].frac / 100.0) * _frqStep, fine ? 6 : 5, fine ? 3 : 2, want[k].txt);
    }
    for (uint8_t i = 0; i < MAX_DIPS; i++) {           // zostaw identyczne, zmaż nieaktualne
        bool same = false;
        for (uint8_t k = 0; k < n && !same; k++)
            if (_labels[i].txt[0] && want[k].txt[0] && want[k].x == _labels[i].x && !strcmp(want[k].txt, _labels[i].txt)) {
                want[k].txt[0] = 0; same = true;
            }
        if (!same) eraseLabel(_labels[i]);
    }
    LCD.setFont(ucg_font_5x8_mr);
    for (uint8_t k = 0; k < n && !uiPending(); k++) {  // dorysuj nowe
        if (!want[k].txt[0]) continue;
        uint8_t i = 0;
        while (_labels[i].txt[0]) i++;
        _labels[i] = want[k];
        color(C_RED);
        LCD.drawVLine(want[k].x, GRID_Y_MIN - 3, 3);
        LCD.setPrintPos(labelX(want[k]), GRID_Y_MIN - 4);
        LCD.print(want[k].txt);
    }
    LCD.setFont(ucg_font_6x13_mf);
}

// ============================================================ remap (podgląd po zmianie widoku)
void remapTrace(const uint16_t *oldS, uint16_t *newS, double oldStart, double oldStep) {
    for (uint8_t i = 0; i < STEPS; i++) {
        double j = (_frqStart + _frqStep * i - oldStart) / oldStep;
        if (j < -0.01 || j > STEPS - 1 + 0.01) { newS[i] = 0; continue; }
        if (j < 0) j = 0;
        uint8_t k = (uint8_t)j;
        if (k >= STEPS - 1) { newS[i] = oldS[STEPS - 1]; continue; }
        uint16_t a = oldS[k], b = oldS[k + 1];
        if (!a || !b) { newS[i] = a ? a : b; continue; }
        newS[i] = a + (int32_t)((int16_t)(b - a)) * (uint16_t)((j - k) * 256) / 256;
    }
}

void onViewChanged(double oldStart, double oldStep) {
    memcpy(_tmpArr, _swrArr, sizeof(_swrArr));
    remapTrace(_tmpArr, _swrArr, oldStart, oldStep);
    drawTrace();                                       // najpierw wykres – natychmiastowa reakcja
    eraseLabels();
    printView();
    printFreqScale();
}

// Czerwona kropka 6x6 na końcu górnej linii (wolne znaki 51-52): zmienia stan na początku i w połowie
// skanu, czyli jedno mignięcie na skan. Zastygła = program stoi.
void heartbeat(uint8_t i) {
    if (i != 0 && i != STEPS / 2) return;
    static bool on = false;
    on = !on;
    if (on) color(C_RED); else LCD.setColor(0, 0, 0);
    LCD.drawBox(312, 0, 6, 6);
}

// ============================================================ skan
bool performScan() {                                   // true = przerwany
    uint32_t w0 = frqToWord(_frqStart), dw = frqToWord(_frqStep);

    DDS_setWord(w0);
    delay(2);                                          // skok z końca na początek pasma
    for (uint8_t i = 0; i < STEPS; i++) {
        double oldStart = _frqStart, oldStep = _frqStep;
        if (pollUI()) { onViewChanged(oldStart, oldStep); return true; }

        DDS_setWord(w0 + dw * i);
        adcStart();                                    // pomiar punktu i w tle...
        heartbeat(i);
        if (i >= 2) drawSegment(i - 1);                // ...a w tym czasie rysujemy poprzedni
        while (!adcDone());
        _swrArr[i] = calcSWR(_frqStart + _frqStep * i);
    }
    drawSegment(STEPS - 1);

    printView();                                       // dokończ, jeśli przerwało je kliknięcie
    printFreqScale();
    markResonances();

    return false;
}

// ============================================================ kalibracja użytkownika
// Nie zapisujemy surowych x, tylko skalujemy tabelę fabryczną stosunkiem pomiar / CAL_REF.
// Dzięki temu pominięte rezystory dostają poprawkę od sąsiadów.
const uint8_t  CAL_STEPS = 5;
const uint16_t CAL_OHM[CAL_STEPS]  PROGMEM = {  50,  100,  150,   250,   400 };
const uint8_t  CAL_NODE[CAL_STEPS] PROGMEM = {   0,    3,    4,     6,     7 };   // indeks w CAL_X
const uint16_t CAL_REF[CAL_STEPS]  PROGMEM = { 106, 2075, 5955, 10525, 13890 };   // średni x z kalibracja/raw_*.txt
const uint16_t X_OPEN_MIN = 12500, X_OPEN_MAX = 35000; // test bez obciążenia: sprawny układ ma ~21000
const uint8_t  CAL_LOW   = 1;                          // węzeł 0 (50 Ω): próg diody, osobna poprawka
const uint16_t CAL_GAP   = 50;                         // minimalny odstęp x między węzłami
const uint16_t CAL_MAGIC = 0xCA02;                     // zmień przy zmianie wzoru na x, CAL_N lub CAL_SWR

uint16_t calSum() {
    uint16_t s = CAL_MAGIC;
    for (uint8_t k = 0; k < CAL_N; k++) s = (s << 1 | s >> 15) ^ _calX[k];
    return s;
}

// Węzeł 1 zawsze w połowie między 0 a 2, czyli prosta bez schodka. Wołane też po odczycie
// z EEPROM, więc kalibracje zapisane starszą wersją (z punktem 75 Ω) działają dalej.
void smoothLow() { _calX[1] = _calX[0] + (_calX[2] - _calX[0]) / 2; }

// EEPROM: suma kontrolna, potem tabela. Czysty EEPROM (0xFF) nie przejdzie sumy.
void loadCal() {
    eeprom_read_block(_calX, (const void *)2, sizeof(_calX));
    if (eeprom_read_word((const uint16_t *)0) != calSum()) memcpy_P(_calX, CAL_X, sizeof(_calX));
    smoothLow();
}

void saveCal() {
    eeprom_update_block(_calX, (void *)2, sizeof(_calX));
    eeprom_update_word((uint16_t *)0, calSum());       // suma na końcu: przerwany zapis = tabela fabryczna
}

void factoryCal() {
    memcpy_P(_calX, CAL_X, sizeof(_calX));
    saveCal();
}

float calRatio(const uint16_t *meas, uint8_t s) { return meas[s] / (float)pgm_read_word(&CAL_REF[s]); }

void buildCal(const uint16_t *meas) {                  // meas: średni x na krok, 0 = pominięty
    uint16_t prev = 0;
    for (uint8_t k = 0; k < CAL_N; k++) {
        int8_t lo = -1, hi = -1;                       // zmierzeni sąsiedzi z tej samej grupy
        for (uint8_t s = 0; s < CAL_STEPS; s++) {
            uint8_t node = pgm_read_byte(&CAL_NODE[s]);
            if (!meas[s] || (node < CAL_LOW) != (k < CAL_LOW)) continue;
            if (node <= k) lo = s;
            if (node >= k && hi < 0) hi = s;
        }
        if (lo < 0) lo = hi;
        if (hi < 0) hi = lo;
        float r = 1;                                   // nikogo w grupie = wartość fabryczna
        if (lo >= 0) {
            r = calRatio(meas, lo);
            uint8_t nl = pgm_read_byte(&CAL_NODE[lo]), nh = pgm_read_byte(&CAL_NODE[hi]);
            if (nh > nl) r += (calRatio(meas, hi) - r) * (k - nl) / (nh - nl);
        }
        float v = min(60000.0f, pgm_read_word(&CAL_X[k]) * r);
        if (v < prev + CAL_GAP) v = prev + CAL_GAP;    // tabela musi rosnąć (dzielenie w xToSWR)
        _calX[k] = prev = v;
    }
    smoothLow();
}

// Średni x z całego pasma (~0,2 s na przebieg), < 0 = brak sygnału.
float measureX(uint8_t passes) {
    uint32_t w0 = frqToWord(DDS_FRQ_MIN), dw = frqToWord((DDS_FRQ_MAX - DDS_FRQ_MIN) / (STEPS - 1));
    float sum = 0;
    for (uint8_t p = 0; p < passes; p++) {
        DDS_setWord(w0);
        delay(2);
        for (uint8_t i = 0; i < STEPS; i++) {
            DDS_setWord(w0 + dw * i);
            adcStart();
            heartbeat(i);
            while (!adcDone());
            float x = calcX(DDS_FRQ_MIN + (DDS_FRQ_MAX - DDS_FRQ_MIN) / (STEPS - 1) * i);
            if (x < 0) return -1;
            sum += x;
        }
    }
    return sum / ((uint16_t)passes * STEPS);
}

enum { EV_NONE, EV_RIGHT, EV_LEFT, EV_RIGHT_LONG, EV_LEFT_LONG, EV_BOTH };

uint8_t calEvent() {                                   // te same zdarzenia co pollUI(), inne znaczenie
    noInterrupts();
    int8_t z = _uiZoom, p = _uiPan;
    bool both = _uiFull;
    _uiZoom = _uiPan = 0; _uiFull = false;
    interrupts();
    if (both) return EV_BOTH;
    if (z) return z > 0 ? EV_RIGHT_LONG : EV_LEFT_LONG;
    if (p) return p > 0 ? EV_RIGHT : EV_LEFT;
    return EV_NONE;
}

// Ekrany kalibracji rysują tylko zmienione znaki. Pamięć znaków leży w buforach wykresu
// (_colTop/_colBot), którego tu nie ma; bit 7 = kolor żółty.
const uint8_t CAL_COLS = 38, CAL_ROWS = 9;
const uint8_t CAL_ROWS_TOP = COLS / CAL_COLS;          // tyle wierszy mieści _colTop, reszta w _colBot

inline uint8_t *calRow(uint8_t row) {
    return row < CAL_ROWS_TOP ? _colTop + row * CAL_COLS : _colBot + (row - CAL_ROWS_TOP) * CAL_COLS;
}

// cały wiersz: tekst z flash + dopisek z RAM, reszta spacje
void calLine(uint8_t row, const __FlashStringHelper *text, bool yellow = false, const char *tail = "") {
    const char *s = (const char *)text;
    uint8_t *shown = calRow(row);
    for (uint8_t col = 0; col < CAL_COLS; col++, shown++) {
        char c = pgm_read_byte(s);
        if (c) s++;
        else if (*tail) c = *tail++;
        else c = ' ';
        uint8_t cell = (yellow && c != ' ') ? c | 0x80 : c;
        if (cell == *shown) continue;
        LCD.drawChar(20 + col * CHAR_W, 40 + row * 22, c, yellow);
        *shown = cell;
    }
}

void calLive(bool test) {                              // SWR na żywo; test = z oceną dla 25 Ω
    char buf[12];
    uint16_t s = (xToSWR(measureX(1)) + 2) / 5 * 5;
    dtostrf(s / 100.0, 5, 2, buf);
    if (test) strcat_P(buf, s >= 160 && s <= 220 ? PSTR("  OK") : PSTR("  --"));
    calLine(4, F("SWR teraz: "), true, buf);
}

// Bez obciążenia wszystko się odbija. Martwy detektor REF wyglądałby na co dzień jak idealna
// antena (SWR 1), dlatego sprawdzamy surowe x, niezależne od zapisanej kalibracji.
// false = wyjście bez zapisu
bool calOpenTest() {
    calLine(0, F("KALIBRACJA  TEST"), true);
    calLine(2, F("Odlacz wszystko od gniazda"));
    calLine(3, F(""));
    calLine(6, F("Krotki prawy = sprawdz"));
    calLine(7, F("Krotki lewy  = pomin"));
    calLine(8, F("Dlugi lewy   = wyjdz bez zapisu"));
    for (;;) {
        calLive(false);
        uint8_t ev = calEvent();
        if (ev == EV_LEFT_LONG) return false;
        if (ev == EV_LEFT) return true;
        if (ev != EV_RIGHT) continue;
        calLine(3, F("Mierze..."), true);
        float x = measureX(2);
        if (x >= X_OPEN_MIN && x <= X_OPEN_MAX) return true;
        if (x >= 0 && x < X_OPEN_MIN) calLine(3, F("Blad! Sprawdz detektor REF (A0)"), true);
        else                          calLine(3, F("Blad! Sprawdz DDS i detektor FWD (A1)"), true);
    }
}

// false = wyjście bez zapisu
bool calSteps() {
    uint16_t meas[CAL_STEPS] = { 0 };
    calLine(6, F("Krotki prawy = zmierz"));
    calLine(7, F("Krotki lewy  = pomin"));
    calLine(8, F("Dlugi lewy   = wyjdz bez zapisu"));
    for (uint8_t step = 0; step < CAL_STEPS; step++) {
        char no[] = { char('1' + step), '/', '0' + CAL_STEPS, 0 }, ohm[8];
        calLine(0, F("KALIBRACJA  "), true, no);
        utoa(pgm_read_word(&CAL_OHM[step]), ohm, 10);
        strcat_P(ohm, PSTR(" om"));
        calLine(2, F("Podlacz rezystor "), false, ohm);
        calLine(3, F(""));

        for (bool next = false; !next; ) {
            calLive(false);
            uint8_t ev = calEvent();
            if (ev == EV_LEFT_LONG) return false;
            if (ev == EV_LEFT) next = true;
            if (ev != EV_RIGHT) continue;
            calLine(3, F("Mierze..."), true);
            float x = measureX(4);
            if (x >= 0) {
                meas[step] = constrain(x, 1.0f, 60000.0f);
                next = true;
            } else calLine(3, F("Brak sygnalu - zmierz jeszcze raz"), true);
        }
    }
    buildCal(meas);
    return true;
}

// 25 Ω nie wchodzi do tabeli: ma ten sam SWR co 100 Ω, więc jest niezależnym testem wyniku.
bool calFinish() {                                     // true = zapisz
    calLine(0, F("KALIBRACJA  KONIEC"), true);
    calLine(2, F("Test (opcjonalny): podlacz 25 om"));
    calLine(3, F("SWR powinien byc od 1.60 do 2.20"));
    calLine(6, F("Dlugi prawy  = zapisz"));
    calLine(7, F("Dlugi lewy   = wyjdz bez zapisu"));
    calLine(8, F(""));
    for (;;) {
        calLive(true);
        uint8_t ev = calEvent();
        if (ev == EV_RIGHT_LONG) return true;
        if (ev == EV_LEFT_LONG)  return false;
    }
}

void calibrate() {
    LCD.clearScreen();
    for (uint8_t k = 0; k < CAL_ROWS; k++) memset(calRow(k), ' ', CAL_COLS);
    calLine(0, F("KALIBRACJA"), true);
    calLine(2, F("Przygotuj rezystory bezindukcyjne:"));
    calLine(3, F("50, 100, 150, 250, 400 om"));
    calLine(4, F("Minimum: 50, 100 i 250 om"));
    calLine(6, F("Krotki prawy = start"));
    calLine(7, F("Krotki lewy  = wyjscie"));
    calLine(8, F("Oba naraz    = przywroc fabryczna"));
    while (_chord);                                    // puszczenie przycisków po wejściu
    calEvent();

    uint8_t ev;
    while ((ev = calEvent()) == EV_NONE);
    bool save = ev == EV_BOTH;
    if (save) factoryCal();
    else if (ev == EV_RIGHT && calOpenTest() && calSteps() && calFinish()) { saveCal(); save = true; }
    if (save) {
        for (uint8_t k = 0; k < CAL_ROWS; k++) calLine(k, k == 4 ? F("Zapisano") : F(""), true);
        delay(1000);
    }
    memset(_colTop, 0, sizeof(_colTop));               // oddaj bufory wykresowi (0 = pusta kolumna)
    memset(_colBot, 0, sizeof(_colBot));
}

static_assert(CAL_ROWS <= CAL_ROWS_TOP * 2, "pamiec znakow kalibracji nie miesci sie w buforach wykresu");

// ============================================================ setup / loop
void splash() {
    color(C_TRACE);
    LCD.setPrintPos(110, 118); LCD.print(F("Arduino SWR Scanner"));
    LCD.setPrintPos(132, 132); LCD.print(F("SQ9ATK 2026"));
}

void setup() {
    pinMode(PIN_LEFT, INPUT_PULLUP);
    pinMode(PIN_RIGHT, INPUT_PULLUP);

    LCD.begin(UCG_FONT_MODE_TRANSPARENT);
    uint8_t th = eeprom_read_byte(EE_THEME);
    setTheme(th < THEMES ? th : 0);                    // czysty EEPROM = 255
    LCD.setRotate90();
    LCD.setFont(ucg_font_6x13_mf);
    LCD.clearScreen();
    splash();

    analogReference(INTERNAL);
    analogRead(A0); analogRead(A1);                    // ustalenie napięcia odniesienia
    DDS_init();
    loadCal();
    OCR0A = 128; TIMSK0 |= _BV(OCIE0A);                // start próbkowania przycisków
    delay(1500);
    if (_chord) { calibrate(); loadCal(); }            // oba trzymane od włączenia; loadCal = cofa niezapisane
    else if (btnR.pressed && btnR.longFired) {         // sam prawy = kolejne schematy, aż puścisz
        do {
            setTheme((_theme + 1) % THEMES);
            splash();
            for (uint16_t ms = 0; ms < 1000 && btnR.pressed; ms++) delay(1);
        } while (btnR.pressed);
        eeprom_update_byte(EE_THEME, _theme);
    }
    calEvent();                                        // kliknięcia sprzed startu nie ruszają widoku

    applyView();
    LCD.clearScreen();
    drawGrid();
    printStaticLabels();
    printFreqScale();
    printView();
}

void loop() {
    performScan();
}
