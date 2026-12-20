# Jetson bench case (X1 top, X2 bottom): assembly

Bench only. On the robot, the torso will be the Jetson's mount and cooling shroud.

**Design:** github.com/crussella0129/Jetson-Orin-Nano-Super-Case v3.1a (GPL-3.0), re-exported by
`cad/src/humanoid_cad/bench/jetson_case.py`. Its README is in `cad/vendor/jetson_case/`. **Two of
our steps differ from that README** (marked below).

## Parts and hardware

- **X1, top half:** the roof, the fan duct and the 3 button holes. The board sits in it.
- **X2, bottom half:** the NVMe recess.
- **Print settings:** PETG, as the files come (X1 roof-down, X2 base-down), no supports, 3-4 walls, 15% gyroid.
- **Screws redesigned 2026-12-15: print X1 and X2 together.** A new half doesn't fit an old one. Each corner now has two
  holes in X2's underside:
  - **the big one closes the case:** M3x16 (M3x18 at most);
  - **the small one, nearest the corner, mounts the case:** an insert, for an M3x16 up through whatever carries it
    (the rover's V2).
- **8 x M3 heat-set inserts, 6 mm long** (from the 3/4/5/6/8 kit): 4 in X1, 4 in X2's underside. The holes are 4.0 x 6.8
  deep, so 8 mm is too long.
- **8 x M3x16 socket head:** 4 close the case, 4 mount it.
- **Optional, later:** three 12 mm momentary buttons (panel 4.0 mm) and stick-on rubber feet.

## Steps

1. **Inserts:** with the M3 tip, the same way as the M4s: 4 into X1 from the open side, and 4 into the small holes in
   X2's underside. Seat them flush and keep them straight. Let them cool.
2. **Prepare the Jetson:**
   - power off and unplug everything;
   - fit the NVMe SSD, if used (the board's underside M.2 slot);
   - check the microSD card is in.

   The case may cover the card slot.
3. **No jumper on the button header** (README differs): the README puts one across pins 5-6. That jumper turns off
   auto power-on, and we keep auto power-on (the Jetson starts when power is applied).
4. **Board into X1:**
   - stand X1 roof-down on the table;
   - lower the board in fan-side down, toward the roof, with the ports lined up with the openings. It only fits one way.
   - Don't force it, and pinch no wires.
5. **Close** (once the buttons are wired, or plan to open it again: the 3 buttons sit in X1's roof and the MT3608
   rides inside):
   - X2 goes on top with its recess over the board's NVMe port, so the 4 big holes line up with X1's inserts;
   - 4 x M3x16 down the 4 big holes in X2 into the inserts;
   - snug them in a cross pattern. Don't crank: the inserts sit in PETG.
6. **Check:**
   - flip it the right way up and add the feet if wanted;
   - plug in the power: the fan should spin and it should boot on its own;
   - then `ssh jetson`.

## Buttons: wiring (DMWD 12 mm, LED 12-24 V, 4 wires each)

Each button is **two separate circuits**: 2 wires for its light and 2 for its switch. **They must never cross:** 12 V on
a Jetson pin destroys it. Wire with the Jetson unplugged.

```
LIGHTS: one MT3608 for all three (set to 12.0 V first)
  Jetson pin 2 (5 V) --> MT3608 VIN+    Jetson pin 6 (GND) --> MT3608 VIN-   (all inside the case, no hole)
  MT3608 OUT+ --> LED + of red, blue, white   (3 joined)
  MT3608 OUT- --> LED - of red, blue, white   (3 joined)

SWITCHES: Jetson 40-pin header, 3.3 V logic
  pin 17 (3.3 V) --10k--+-- pin 29 <-- red   STOP       switch wire 1
                 --10k--+-- pin 31 <-- blue  SNAP/MARK  switch wire 1
                 --10k--+-- pin 33 <-- white SHUTDOWN   switch wire 1
  pin 30 (GND) <-- switch wire 2 of all three (joined)
```

- **Picture:** [pictures/jetson_buttons_header.png](pictures/jetson_buttons_header.png) shows the header pins and one
  button's circuit. Suggested jumper colours: red = 5 V, black = ground, orange = 3.3 V, and each button's signal in its
  ring's colour (purple for the red button).
- **DMWD wire colours (no pin markings, pre-soldered under heat-shrink):** red/black should be the LED (+/-) and
  yellow/green the switch. Prove it on each button, nothing connected to the Jetson:
  1. **Find the switch** (meter on the beep setting, no power): yellow-green beeps only while the button is held.
     If it beeps when released and stops when pressed, it's still the switch (normally closed): tell Claude so the
     software reads it the other way round.
  2. **Prove it's separate from the light** (still no power): yellow to red, yellow to black, green to red, green to
     black, each pressed and released. **None may ever beep.**
  3. **Light it, away from the Jetson:** MT3608 on a phone charger, set to 12.0 V. Red to OUT+, black to OUT−: the
     ring lights. If it doesn't, check the converter reads 12 V and tell Claude before swapping anything.
  4. **Voltage proof** (with the ring still lit): meter on DC volts, black probe on OUT−, red probe on yellow, then
     green, each pressed and released. **All must read about 0 V.** That proves 12 V can't reach a Jetson pin.

  Then flag the wires with tape: red/black "12V", yellow/green "JETSON". Either switch wire can go to the GPIO pin.
- **Kept free:** pins 3/5 (I2C, for the IMU) and pin 32 (fan PWM).
- **Count pins carefully:** pin 1 (3.3 V) and pin 2 (5 V) sit side by side at the corner, and 5 V on a GPIO pin can
  damage it. The converter is powered from the header, not a USB cable, because the case has no way to route a cable
  back inside (2026-12-05).
- **Pull-ups:** the 10k resistors hold each input high until its button pulls it to ground. The Orin's internal pulls
  vary by pin, so don't rely on them.
- **Connections:**
  - Jetson end: female Dupont jumpers pushed onto the pins. Never solder to the Jetson.
  - Button end: solder each jumper to a button wire and cover it with heat-shrink. Do the same for the resistors and the
    three-way splices.
- **Order:**
  1. Set the MT3608 to 12.0 V on a phone charger with nothing attached.
  2. Identify every wire on each button with the 4 checks above (the colour bullet), which also lights each ring from
     the converter alone.
  3. Light all 3 rings together from the converter.
  4. Build the switch side.
  5. Take a photo before the first power-up.
- **Software:** read the 3 inputs, checking each pin's press/release on the real board first.
- **STOP is a second layer only:** the motor power switch and the CAN timeout stay the real e-stop.
- **Recovery mode (for reflashing):** a jumper on button-header pins 9-10, not a button.
