# J1850VPW <----> CAN bus Bridge
This project is a J1850VPW to CAN bus bridge that allows 2 way or unidirectional communication. The schematic is available in the SCH folder, and some Arduino example code is available in the example folder for U2.
![PCB](IMG20260827161840.jpg)
## J1850VPW
For details about the J1850VPW side, check its firmware and documentation here: https://github.com/garnerm91/J1850VPW_USB This is running on U4. Since the J1850VPW is bit-banged, I use a dedicated microcontroller to handle it.
## Pinout 
J5 (MAIN DSUB)
| Pin | Signal | Description |
| --- | --- | --- |
| **1** | GND | Ground / Chassis reference |
| **2** | VBATT | Main battery power supply |
| **3** | Ignition | Ignition signal / Switched power input |
| **4** | CAN low | Controller Area Network (CAN) low-speed line |
| **5** | CAN high | Controller Area Network (CAN) high-speed line |
| **6** | NC | Not Connected |
| **7** | NC | Not Connected |
| **8** | NC | Not Connected |
| **9** | J1850VPW | SAE J1850 Variable Pulse Width communication line |

J3/J4 (programming)
| Pin | Signal | Description |
| --- | --- | --- |
| **1** | 3P3V | +3.3V Power Supply |
| **2** | SWDIO | Serial Wire Data Input/Output (SWD) |
| **3** | NRST | Master System Reset (Active Low) |
| **4** | SWCLK | Serial Wire Clock (SWD) |
| **5** | GND | Ground Reference |
| **6** | NC | Not Connected |

## Products to help with this project
Canable clone: https://amzn.to/4iz3HLX 
OBDlink: https://amzn.to/3Susgzd
DB9 screw terminal: https://amzn.to/3SfZnXv
STlink clone: https://amzn.to/3UqHYMe <--- needed to flash it.

# Video
[![Rev C video](https://img.youtube.com/vi/VWygxDKdDBc/0.jpg)](https://youtu.be/VWygxDKdDBc)

# Support me!
If you want to buy one from me, you can find it on my eBay account. https://www.ebay.com/usr/mattus.i8wvojtcv
You can also support me by contributing code/project. A good way to reach me is matt@untilbroken.com 

