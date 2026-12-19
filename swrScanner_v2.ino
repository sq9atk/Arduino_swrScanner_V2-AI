// Arduino SWR Scanner v2 — SQ9ATK 2019/2026
// AD9850 DDS + ILI9341 (Ucglib, SW SPI) + mostek z detektorami na A0 (REF) / A1 (FWD)
//
// Przyciski: krótki PRAWY/LEWY = przesuw osi X w prawo/lewo,
//            długi PRAWY = przybliż, długi LEWY = oddal (z powtarzaniem), OBA = całe pasmo.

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
const uint8_t ADC_SETTLE = 10;         // odrzucone konwersje po zmianie f (~0,5 ms) – ustalenie detektora
const float   ZERO_REF   = 2.8;        // odczyt detektorów przy uśpionym DDS (średnia z pomiarów)
const float   ZERO_FWD   = 2.7;

// ============================================================ wyświetlacz i geometria
Ucglib_ILI9341_18x240x320_SWSPI LCD(8, 7, 6, 5, 4); // sclk, data, cd, cs, reset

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
// x = REF / FWD^2 * 10^7. FWD^2, bo słaby REF rośnie na diodzie z kwadratem amplitudy –
// spadek mocy DDS z częstotliwością skraca się sam i nie trzeba korekty przechyłu.
// Poniżej SWR ~1,5 detektor REF prawie nie przewodzi: 50 i 75 Ω są nierozróżnialne.
const uint16_t CAL_X[]   PROGMEM = { 250, 450, 1790, 3180, 8290, 10980, 13190, 16300, 17600 };
const uint16_t CAL_SWR[] PROGMEM = { 100, 150,  172,  200,  300,   400,   500,   800,  1000 };
const uint8_t  CAL_N = sizeof(CAL_X) / sizeof(CAL_X[0]);

uint16_t calcSWR() {                                   // SWR x100
    float ref = adcSum[0] / (float)ADC_OVS - ZERO_REF;
    float fwd = adcSum[1] / (float)ADC_OVS - ZERO_FWD;
    if (fwd < 5) return 1000;                          // brak sygnału ≠ idealne dopasowanie
    float x = 1e7 * ref / (fwd * fwd);
    uint16_t x0 = pgm_read_word(&CAL_X[0]), s0 = pgm_read_word(&CAL_SWR[0]);
    if (x <= x0) return s0;
    for (uint8_t k = 1; k < CAL_N; k++) {              // prosta między punktami tabeli
        uint16_t x1 = pgm_read_word(&CAL_X[k]), s1 = pgm_read_word(&CAL_SWR[k]);
        if (x < x1) return s0 + (x - x0) * (s1 - s0) / (x1 - x0) + 0.5;
        x0 = x1; s0 = s1;
    }
    return 1000;
}

// ============================================================ rysowanie różnicowe
inline uint8_t swrToY(uint16_t s) {
    int y = GRID_Y_MAX - ((int32_t)(s - 100) * Y_PER_SWR + 50) / 100;   // +50 = zaokrąglenie
    if (y <= GRID_Y_MIN)    y = GRID_Y_MIN + 1;
    if (y >= GRID_Y_MAX - 3) y = GRID_Y_MAX - 3;
    return y;
}

inline bool isVGrid(int px) { return px == X1_MID || px == X2_MID || px == X3_MID; }

void eraseV(int px, int y0, int y1) {                  // zamaż z odtworzeniem siatki
    if (y1 < y0) return;
    bool vg = isVGrid(px);
    if (vg) LCD.setColor(0, 200, 0); else LCD.setColor(0, 0, 0);
    LCD.drawVLine(px, y0, y1 - y0 + 1);
    if (vg) return;
    LCD.setColor(0, 200, 0);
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
        LCD.setColor(255, 255, 0);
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
const uint8_t HDR_COLS = 53, AXIS_W = 6, CHAR_W = 6;
char _hdrTxt[HDR_COLS], _axisTxt[5][AXIS_W];

void putText(char *shown, int x, int y, const char *s, bool yellow) {
    for (; *s; s++, shown++, x += CHAR_W) {
        if (*s == *shown) continue;
        if (uiPending()) return;
        LCD.setColor(0, 0, 0);
        LCD.drawBox(x, y - 10, CHAR_W, 12);
        if (*s != ' ') {
            LCD.setColor(255, 255, yellow ? 0 : 255);
            LCD.setPrintPos(x, y);
            LCD.print(*s);
        }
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
    LCD.setColor(0, 200, 0);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR2, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR3, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR5, GRID_WIDTH - 2);
    LCD.drawHLine(GRID_X_MIN + 1, Y_SWR8, GRID_WIDTH - 2);
    LCD.drawVLine(X1_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    LCD.drawVLine(X2_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    LCD.drawVLine(X3_MID, GRID_Y_MIN + 1, GRID_HEIGHT - 2);
    LCD.setColor(255, 255, 255);
    LCD.drawRFrame(GRID_X_MIN, GRID_Y_MIN, GRID_WIDTH, GRID_HEIGHT, 1);
}

void printStaticLabels() {
    LCD.setColor(255, 255, 255);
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
// ZOOM:6  SPAN: 14.00 - 14.50 MHz SHIFT STEP:125.00 kHz
void printView() {
    double shift = ZOOM_SPANS[_zoom] / 4;              // o tyle przesuwa krótkie kliknięcie (MHz)
    bool   mhz   = shift >= 1;
    hdrText(0, "ZOOM:", false);        hdrNum(5, _zoom, 1, 0);
    hdrText(8, "SPAN:", false);        hdrNum(14, _frqStart, 5, 2);
    hdrText(20, "-", true);            hdrNum(22, _frqStop, 5, 2);
    hdrText(28, "MHz", false);
    hdrText(32, "SHIFT STEP:", false);
    if (_zoom == 0) { hdrText(43, "   ---", true); hdrText(50, "   ", false); }   // całe pasmo – nie ma dokąd przesuwać
    else {
        hdrNum(43, mhz ? shift : shift * 1000, 6, 2);
        hdrText(50, mhz ? "MHz" : "kHz", false);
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
        LCD.setColor(255, 0, 0);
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
        if (i >= 2) drawSegment(i - 1);                // ...a w tym czasie rysujemy poprzedni
        while (!adcDone());
        _swrArr[i] = calcSWR();
    }
    drawSegment(STEPS - 1);

    printView();                                       // dokończ, jeśli przerwało je kliknięcie
    printFreqScale();
    markResonances();

    return false;
}

// ============================================================ setup / loop
void setup() {
    pinMode(PIN_LEFT, INPUT_PULLUP);
    pinMode(PIN_RIGHT, INPUT_PULLUP);

    LCD.begin(UCG_FONT_MODE_TRANSPARENT);
    LCD.setRotate90();
    LCD.setFont(ucg_font_6x13_mf);
    LCD.clearScreen();
    LCD.setColor(255, 255, 0);
    LCD.setPrintPos(110, 118); LCD.print(F("Arduino SWR Scanner"));
    LCD.setPrintPos(126, 132); LCD.print(F("SQ9ATK  v2"));

    analogReference(INTERNAL);
    analogRead(A0); analogRead(A1);                    // ustalenie napięcia odniesienia
    DDS_init();
    delay(1500);

    applyView();
    LCD.clearScreen();
    drawGrid();
    printStaticLabels();
    printFreqScale();
    printView();

    OCR0A = 128; TIMSK0 |= _BV(OCIE0A);                // start próbkowania przycisków
}

void loop() {
    performScan();
}
