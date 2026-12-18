# Dustling MG90S • rear service prototype

**Unpowered fit study only. Use the inert pack gauge. Leave both USB ports and the battery disconnected.** The rear connector and component spaces are mechanical estimates. No charger schematic, protection circuit, PCB layout, firmware driver or working charging path is included. The original belly USB port remains for programming.

## Mechanical trial

All new dimensions in mm are design guesses. Keep the 198.9 mm standing assembly, neck, servos, head and arm brackets. Substitute the revised electronics tray and chest shell as a pair. Inspect in a slicer and plan supports before printing. The new opening is 45 × 15.5 in rear projection. Trim the back electrode to the upper portion above torso z = 21.3, keeping its existing feed hole. Retest touch sensitivity.

1. Check the 37.4 × 13.7 × 8 rigid dummy in the tray. Slide in from behind. Do not force it under the rail tabs. Check travel again with mock leads on the right.
2. The removable panel carries the slide switch and an estimated 32 × 9.8 × 1 PCB. Mock the board with an insulating spacer and attach it to the flat inner face with thin adhesive for a fit trial. Check the switch pocket, plug mouth and solder clearances against samples. The switch and USB mating loads need a retained carrier before live use.
3. Fit two M1.6 × 8 pan-head screws from behind. Check the 1.3 pilots on scrap and stop if the plastic splits. The thread-root model gives 3.2 of nominal engagement. Inspect for stripping on repeated changes. Keep the switch and USB opening clear of fabric.
4. Try the removable cover, open the flap, unplug the mock harness and pull the panel back before sliding the pack out. The CAD extraction test assumes all cables detached. Verify finger access, connector release, stock lead lengths and slack on a physical mockup. If the plugs cannot be released, remove the cover and split the shell first. A quick swap is unproven.

## Washable cover trial

Use cover.svg at actual size for the hinged flap. Centre it on the opening, offset 1.5 toward the lead side. Bind the opening, sew the flap to the fabric above it and sew soft hook-and-loop tabs to the side margins. Use a concealed separating coil zipper along a side seam away from the arms and the touch patch. Size the zipper on the draped cover. Give it a fabric guard. Use separate slip-on mittens, boots and hood so the fabric can lift off without pulling the wiring. Keep electrodes and pouch on the hard shell. Remove all fabric for washing, following its care label. Refit only when fully dry.

## Loom and modular replacement

Existing arm leads use separate J_ARML and J_ARMR plugs. Each leg uses J_LEGL or J_LEGR for pitch and knee plus its own J_ROLLL or J_ROLLR. Label the harness on both ends and disconnect at the main board before removing brackets. The trunk harness remains with the body. The rear variant replaces the insulated balance cap with a connector envelope and reserves a custom four-signal flex for switch control, ground, SDA and SCL. The main board needs a matching J_SERVICE footprint in place of J_SW. The narrow flex, switch breakout, mating housings and balance adapter are unverified. Never alter pack leads to match the estimate.

## Electrical release blockers

The current 160 mAh EcoPower ECP-4018 listing specifies 1C maximum, equivalent to 160 mA. Confirm the manufacturer's actual pack label, polarity, balance connector, thermistor, allowable precharge and termination limits. The TI BQ25887 provides two-cell balancing but defaults to 1500 mA. Reject a direct connection or software-only current setting. No charger is approved for this model.

A new design needs an independent hardware current ceiling below the verified pack limit including tolerance, safe reset and watchdog behavior, pack temperature sensing, independent per-cell protection and balancing, input current control, USB-C sink configuration and reverse isolation. Require hardware motor inhibit during charging and a separate logic supply for the eyes. The existing power switch alone cannot do this. Validate with a battery simulator and fault injection before considering cells. Measure thermal behavior inside the final enclosure and verify the servo power path separately.

The display demo accepts simulated gauge and charger flags. Real percentage needs a calibrated pack gauge. Stale or invalid data hides the value. Do not infer charge completion from USB presence. The PCB and component boxes reserve space only. A larger board or different pack may be needed.

References
- [Pack listing](https://superstitionhobbies.com/products/ecopower-ecp-4018-electron-2s-30c-lipo-battery-pack-7-4v-160mah-axial-scx30-w-ph2-0-connector)
- [TI BQ25887 data sheet, REG01](https://www.ti.com/lit/ds/symlink/bq25887.pdf)

## Proposed power architecture for schematic review

| Interface | Candidate function | Required check |
| --- | --- | --- |
| Rear USB-C | Sink-only 5 V input, separate CC pull-downs, ESD and reverse-blocking current limit | Cable orientation, source availability and input budget including the eyes |
| Charge rail | Current-limited boost with independent shutdown feeding [TI BQ25171-Q1](https://www.ti.com/product/BQ25171-Q1) | Select boost after checking the charger's headroom at full pack voltage and worst-case heat at low pack voltage |
| Charger | Resistor-set two-cell linear charger. Initial study target 100 mA, a design guess | TI specifies 10–800 mA adjustment and ±10% current accuracy. 110 mA at +10% excludes resistor tolerance and faults. Validate all modes, temperature cutoff, chemistry, timeout and single faults |
| Protected pack | [TI BQ28Z610-R1](https://www.ti.com/product/BQ28Z610-R1) with cell taps, temperature sensor, shunt and disconnect FETs on a matched protected pack | TI lists two-cell support, balancing, protection, I2C and 100 mAh minimum capacity. Verify calibration, disconnect limits, pulse load and pack fit. The stock pack is not assumed to contain these parts |
| Main board | Only a protected pack output may feed the motor buck. USB presence must inhibit motors in hardware. Isolate programming and charge power inputs | Test both USB ports together, motor lockout on reset and faults, backfeed, cell imbalance and unplug transitions |
| Eye data | Fuel gauge state of charge plus independently read input, charge and fault status | Feed eyes.js through a future interface driver. Never use the display state as power-control logic |

The three-wire balance lead in this mechanical study is a space reservation. It cannot carry a separate thermistor, gauge bus and protected power path. Revise the pack adapter, signals and geometry once a pack and board are selected. Do not bypass pack protection with a parallel charging connection. No release for energized use.
