# Pin usage

All GPIO pins referenced in the codebase, grouped by GPIO instance.
Sources: `src/Main.c` (LTDC, QSPI, ADC, LEDs, button, USART) and
`src/bsp/bsp.c` (`bsp_init_ext_mem`, SDRAM via FMC — raw register writes).

> SDRAM pins are configured as FMC alternate-function in `bsp_init_ext_mem`
> via direct `MODER`/`AFR` writes.

> Entries marked **(planned)** are reserved for the joystick/button wiring
> but not yet configured anywhere in firmware.

## GPIOA

| Pin | Use |
|-----|-----|
| PA0 | ADC1 analog in — Joy X |
| PA1 | ADC1 analog in — Joy Y |

## GPIOB

| Pin | Use |
|-----|-----|
| PB4 | Button (planned) |
| PB10 | USART3 TX (AF7, ST-LINK VCP) |
| PB11 | USART3 RX (AF7, ST-LINK VCP) |
| PB15 | Button (planned) |

## GPIOC

| Pin | Use |
|-----|-----|
| PC11 | QSPI bank 2 (AF9) |
| PC13 | User button (input) |

## GPIOD

| Pin | Use |
|-----|-----|
| PD0 | SDRAM |
| PD1 | SDRAM |
| PD3 | Button (planned) |
| PD7 | LCD DISP enable (output) |
| PD8 | SDRAM |
| PD9 | SDRAM |
| PD10 | SDRAM |
| PD11 | QSPI (AF9) |
| PD14 | SDRAM |
| PD15 | SDRAM |

## GPIOE

| Pin | Use |
|-----|-----|
| PE0 | SDRAM |
| PE1 | SDRAM |
| PE7 | SDRAM |
| PE8 | SDRAM |
| PE9 | SDRAM |
| PE10 | SDRAM |
| PE11 | SDRAM |
| PE12 | SDRAM |
| PE13 | SDRAM |
| PE14 | SDRAM |
| PE15 | SDRAM |

## GPIOF

| Pin | Use |
|-----|-----|
| PF0 | SDRAM |
| PF1 | SDRAM |
| PF2 | SDRAM |
| PF3 | SDRAM |
| PF4 | SDRAM |
| PF5 | SDRAM |
| PF6 | QSPI (AF9) |
| PF7 | QSPI (AF9) |
| PF8 | Joystick press button (planned) |
| PF9 | QSPI (AF10) |
| PF10 | QSPI CLK (AF9) |
| PF11 | SDRAM |
| PF12 | SDRAM |
| PF13 | SDRAM |
| PF14 | SDRAM |
| PF15 | SDRAM |

## GPIOG

| Pin | Use |
|-----|-----|
| PG0 | SDRAM |
| PG1 | SDRAM |
| PG4 | SDRAM |
| PG5 | SDRAM |
| PG6 | QSPI (AF10) |
| PG8 | SDRAM |
| PG9 | QSPI (AF9) |
| PG14 | QSPI (AF9) |
| PG15 | SDRAM |

## GPIOH

| Pin | Use |
|-----|-----|
| PH1 | LTDC (AF14) |
| PH2 | QSPI (AF9) |
| PH3 | QSPI (AF9) |
| PH5 | SDRAM |
| PH6 | SDRAM |
| PH7 | SDRAM |
| PH8 | SDRAM |
| PH9 | LTDC (AF14) — reconfigured over the SDRAM setup done in `bsp_init_ext_mem` |
| PH10 | SDRAM |
| PH11 | SDRAM |
| PH12 | SDRAM |
| PH13 | SDRAM |
| PH14 | SDRAM |
| PH15 | SDRAM |

## GPIOI

| Pin | Use |
|-----|-----|
| PI0 | LTDC (AF14) |
| PI1 | LTDC (AF14) |
| PI2 | Button (planned) |
| PI9 | LTDC (AF14) |
| PI12 | LTDC (AF14) |
| PI13 | Red LED (output) |
| PI14 | LTDC (AF14) |
| PI15 | LTDC (AF14) |

## GPIOJ

| Pin | Use |
|-----|-----|
| PJ0 | LTDC (AF14) |
| PJ2 | LTDC (AF14) |
| PJ3 | LTDC (AF14) |
| PJ4 | LTDC (AF14) |
| PJ5 | LTDC (AF14) |
| PJ6 | LTDC (AF14) |
| PJ7 | LTDC (AF14) |
| PJ8 | LTDC (AF14) |
| PJ9 | LTDC (AF14) |
| PJ10 | LTDC (AF14) |
| PJ11 | LTDC (AF14) |
| PJ12 | LTDC (AF14) |
| PJ13 | LTDC (AF14) |
| PJ14 | LTDC (AF14) |
| PJ15 | LTDC (AF14) |

## GPIOK

| Pin | Use |
|-----|-----|
| PK0 | LCD backlight (output) — first set as LTDC AF14, then reconfigured to output |
| PK2 | LTDC (AF14) |
| PK3 | LTDC (AF14) |
| PK4 | LTDC (AF14) |
| PK5 | LTDC (AF14) |
| PK6 | LTDC (AF14) |
| PK7 | LTDC (AF14) |
