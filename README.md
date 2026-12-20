# Arduino SWR Scanner v2

Nowe oprogramowanie do analizatora antenowego SWR Scanner na Arduino, napisane z pomocą AI.
Płytka skanera nie wymaga żadnych modyfikacji.

Aktualna wersja: **2.4.0**

Opis, zdjęcia i film: [artykuł na vhf.com.pl](https://vhf.com.pl/artykuly/arduino-swr-scanner-v2-nowe-oprogramowanie-napisane-z-pomoca-ai)

## Co potrafi

- zakres 0,5-32 MHz, zoom od całego pasma do wycinka 100 kHz
- kalibracja rezystorami za pomocą dwóch przycisków, bez komputera i bez kompilowania
- test detektorów przed kalibracją
- oznaczanie dołków SWR, czyli miejsc dobrego dopasowania
- trzy schematy kolorów: czarny, biały i oscyloskop

## Pliki

| Plik | Do czego służy |
|---|---|
| `swrScanner_v2.ino` | kod źródłowy dla Arduino IDE |
| `swrScanner_v2.hex` | gotowy program do wgrania bez kompilowania |
| `flash.sh` | wgrywanie pliku HEX na Linuksie |

## Wgrywanie

**Arduino IDE:** plik `swrScanner_v2.ino` musi leżeć w folderze `swrScanner_v2`. Zainstaluj bibliotekę **Ucglib**
i wybierz płytkę Arduino Nano. Jeśli wgrywanie nie rusza, wybierz procesor *ATmega328P (Old Bootloader)*.

**Gotowy HEX na Linuksie:** potrzebny jest program `avrdude`.

```bash
bash flash.sh
```

## Podłączenie

| Element | Piny Arduino Nano |
|---|---|
| wyświetlacz ILI9341 240x320 | SCLK D8, DATA D7, CD D6, CS D5, RESET D4 |
| generator AD9850 | RESET D9, DATA D10, FQ_UD D11, W_CLK D12 |
| przyciski do masy | lewy D2, prawy D3 |
| detektory | fala odbita A0, fala padająca A1 |

## Obsługa

- krótko prawy lub lewy: przesuwanie wykresu, gdy użyto zoomu
- długo prawy: przybliżenie, długo lewy: oddalenie
- oba naraz: powrót do całego pasma
- prawy trzymany przy włączaniu zasilania: zmiana kolorów
- oba trzymane przy włączaniu zasilania: kalibracja

## Kalibracja

Potrzebne są rezystory 50, 75, 100, 150, 250 i 400 omów. Minimum to 50, 100 i 250 omów.
Skaner prowadzi krok po kroku i zapamiętuje wynik po wyłączeniu zasilania.
Na pierwszym ekranie kalibracji wciśnięcie obu przycisków naraz przywraca ustawienia fabryczne.

## Ograniczenia

- program był sprawdzany na jednym egzemplarzu
- prosty mostek z diodami słabo rozróżnia SWR poniżej około 1,5
- śmieci na ekranie: ustaw `LCD_SLOW` na `1` w pliku `.ino` i skompiluj ponownie

Poprzednia wersja programu: [Arduino_swrScanner](https://github.com/sq9atk/Arduino_swrScanner)
