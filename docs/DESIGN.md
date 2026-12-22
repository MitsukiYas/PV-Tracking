# Visual style

One style for the SCADA, the figures and the results page. The idea comes from the site: the climate data are from Arequipa, a city built in pale volcanic stone (*sillar*), with the indigo and ochre walls of the Santa Catalina monastery.

**The hillside section is the main element.** Wherever a tracker is drawn it uses the real proportions (2.28 m wide, 5.70 m apart, on a 10° slope), in the manner of an engineering section: thin lines, hatching under the ground line, a protractor for the angle.

## Colour

| Name | Hex | Used for |
|---|---|---|
| Sillar | `#EDEFEA` | Page background |
| Paper | `#F6F7F3` | Chart and input surfaces |
| Basalt | `#1B2230` | Text, the target, dark bars |
| Ash | `#59616B` | Secondary text, limits |
| Hairline | `#C9CDC5` | Rules, axes |
| Indigo | `#2F4FB5` | The row and its control: always "what we do" |
| Ochre | `#C77700` | The sun, the wind, and the flat-ground method it is compared with |
| Teal | `#0C8F86` | Third series, only when needed |
| Fault red | `#B3261E` | Faults only. Never a series |

Indigo, ochre and teal were checked for colour blindness on Paper (worst adjacent pair ΔE 12.5, target 8).

## Rules

- **Type:** Bahnschrift, the DIN lettering of road signs and machine plates, included in Windows. On other systems, DIN Alternate or the system sans-serif. Sentence case, no all-caps labels.
- **Layout:** hairlines and alignment separate things, not boxes. A filled box means a state that needs attention.
- **SCADA:** normal operation is grey and indigo. Ochre appears with wind and red with a fault, so a colour change always means something.
- **Charts:** one vertical axis each. Limits are dashed and carry their value. Lines are named where they end. Several days are drawn as small multiples, not as overlapping colours.
- **Numbers** always appear with their limit, and with their condition when they have one.
