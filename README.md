# Engine-Monitoring-System
Vibe coded esp32 that monitors engine temp, oil pressure, fuel level and battery voltage and broadcasts it over a local wifi network 

![Build Photo 1](IMG_3967.jpeg)
![Build Photo 2](IMG_3973.jpeg)

## PARTS LIST 
 ### OIL PRESSURE
  - 0-100 psi, 0.5-4.5V, 5V, 3-wire transducer (1/8" NPT)
  -	Brass 1/8" NPT tee plus thread adapters to match your port
  -	Oil-resistant anaerobic thread sealant (not Teflon tape)
  - 10k and 15k 1% resistors (a plain divider to bring 4.5V down to about 2.7V)
### COOLANT TEMP
- NTC coolant temp sender (1/8" or 3/8" NPT to match a spare port)
-	2.2k 1% resistor
-	Thread adapters and coolant-resistant sealant
### BATTERY VOLTAGE
-	DIYables 0-25V voltage sensor module (built-in 5:1 divider, so no resistors or capacitor needed)
-	3.3V zener diode on the ADS1115 input for protection
-	Calibrate against a multimeter
### FUEL LEVEL
-	Tap the existing tank sender wire passively, with shared ground, into an ADS1115 input.
-	Add a 3.3v zener on a divider circut to protect the ESP32 
-	Calibrate empty, half, and full into a small lookup table.
### WIRING  
-	3-conductor shielded 22 AWG cable for sensors
-	16 AWG primary wire for power
-	Waterproof 3-pin connectors (Weather Pack)
-	Adhesive-lined heat-shrink butt connectors, ring terminals, terminal blocks, zip ties
-	1% resistor assortment kit (normal 1/4 W metal film resistors)



