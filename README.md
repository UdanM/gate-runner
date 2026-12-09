# Gate Runner

**Created by [Udan M (@UdanM)](https://github.com/UdanM).**

Gate Runner is a browser obstacle course for a virtual drone. Tilt an ESP32-connected motion sensor or use the keyboard to fly through glowing gates. Each clear increases your score, and the gates get narrower and approach faster as the run progresses.

## Play in a browser

1. Download this repository and open `index.html`.
2. Click **Demo**. Steer with the arrow keys or move the pointer over the play area.
3. After a missed gate, click **Fly again**. Your best score lasts until you refresh the page.

No build step, dependencies, or hardware are needed for Demo.

## Fly with a motion sensor

Use desktop Chrome or Edge, an ESP32, and an MPU6050 at I²C address `0x68`. Connect VCC to 3V3, GND to GND, SDA to GPIO 21, and SCL to GPIO 22. The ESP32 firmware is included in [`my_drone/my_drone.ino`](my_drone/my_drone.ino).

1. Connect the ESP32 via USB. In Arduino IDE, install the **esp32** board package by Espressif Systems if needed.
2. Open `my_drone/my_drone.ino`, select **ESP32 Dev Module** and your board's serial port, then click **Upload**. The sketch uses the ESP32 core's built-in `Wire` library.
3. Close the Serial Monitor or any visualizer using the port. Open `index.html`, click **Connect board**, and choose the ESP32 serial port.
4. Hold the board in your neutral position and click **Zero** or press **Z**.
5. Click **Launch**. Roll steers left and right, and pitch steers up and down.

The included sketch sends newline-terminated `roll/pitch/yaw` angles in degrees at 115200 baud. For example, `1.25/-3.40/90.02` is one reading. Steering uses roll and pitch.

## Credits

Udan M created Gate Runner and developed its ESP32 sketch during the IMU sensing workshop. OpenAI Codex assisted with implementation and documentation. The hardware setup and serial protocol come from [fredch16's IMU sensing workshop](https://github.com/fredch16/imu-sensing-workshop).

