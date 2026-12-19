# Team 39 - Inventory and material traceability system

PCBCupid Hardware Hackathon 4.0, Problem 02.

## Run the firmware
1. Arduino IDE with the ESP32 core. Libraries: Adafruit SSD1306, Adafruit GFX, MFRC522.
2. Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled, Flash Size: 4MB, PSRAM: Disabled.
3. Copy `Team39_Inventory/secrets.example.h` to `secrets.h` and fill it in.
4. Upload `Team39_Inventory/Team39_Inventory.ino`.

## Run the website
    cd dashboard
    python server.py
Open http://localhost:8000. The board and the PC must be on the same network.

## Use
STORE loads BOARD 4mm (10 sheets) and takes the starting depth. PRODUCTION counts sheets
removed from the change in ultrasonic depth.

## Known limitations
- The RFID reader on our PCB currently has a hardware fault.
- SD offline logging is switched off.
- Counting with real sheets is not yet verified.
