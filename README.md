# SENTINEL

![Sentinel](photos/01_final_drone.jpg)

(READ THE STORY FOR MORE CONTEXT OF ITS FLIGHT STATUS)

Hey, I'm Burhan, and this is Sentinel, my first ever drone. I wanted to build a drone that finds a fire and puts it out with water, and I built it in my room with limited parts and money.

The unusual  bit: instead of a Raspberry Pi, it uses an old Android phone as the brain and an ESP32 to control the hardware, talking over USB.

**Current status:** it's a prototype and it does **not fly properly yet**. The fire detection and water spray parts are what I demonstrated. Please don't use it on real fires.

## How it works

1. A **Galaxy A32** (just the board) runs the camera app, which looks for flames.
2. An **MLX90640 thermal camera** on the drone's ESP32 checks that there's real heat.
3. The **ESP32** aims the nozzle with a small servo and switches the pump on.
4. A homemade **control panel** (ESP32, joysticks, buttons, arm switch and a 3.5" screen) talks to the drone over ESP-NOW. A Huawei Y9s in the same case is the viewer screen.

## What's inside

| Part | What I used |
|---|---|
| Frame | 10 inch carbon |
| Motors | Hobbywing XRotor 3115 900KV |
| ESC | 4-in-1 60A (its power output is now faulty) |
| Battery | 6S LiPo |
| Electronics | ESP32 x2, Galaxy A32, MLX90640, M100 GPS, MTF-01, WS2812B LEDs |
| Water system | 12V pump, tubing, nozzle, 9g servo |

The full list, wiring and setup are in `docs/`.

**About detection:** I trained YOLO11n models on the Roboflow *fire-smoke-detection-yolov11* dataset. They were unreliable on a small candle flame, so the app uses a flame colour detector by default, with the AI model as an option and the thermal camera for confirmation.

**About flight:** the flight controller died after the crash, so the current code drives the ESC straight from the ESP32. That spins the motors for demos. It is not flight control.

## Repo layout

```
3d-parts/   control panel panels and water cannon enclosure
android/    Sentinel Viewer and the drone vision app
code/       drone and control panel ESP32 sketches
models/     trained .tflite models
docs/       parts list, wiring and pinout, setup
photos/     build and final photos
```

## The story

Here are some of the things I learned along the way.

This was an autonomous drone project, using an ESP32 and a phone for the telemetry and the AI part. People usually use a Raspberry Pi or something like that, but I took a different route. From the research I did, I haven't found anyone doing exactly this. It might exist, not everything is on the internet.

### Was I successful?

For a project of this scale, made out of my room with limited resources and money, the straight answer is: **not successful YET.**

### Where did I go wrong?

This being my first drone, there isn't just one thing that makes up a drone. There's software, hardware, weight distribution and so much more. I'm not a professional, so it did not go as planned. But I'm not done with it.

### What happened to the drone?

The night before my competition, during a test flight, I tried to throttle down and it went completely nuts. It rolled, shut off, the battery flew off and it crashed on its own. My 60A ESC had shorted.

The ESC was a really cheap one from China, and for a 10 inch 6S drone I should have used a proper branded one. Another possibility is mechanical torque overriding the motors, but I'm not sure if it hit something.

After the crash I checked the voltage from the ESC to the flight controller: **22.5V** 💔. It's supposed to be 5V. My guess is a capacitor shorted and sent battery voltage straight to the flight controller mid flight. I'd say the blame is 50-50, because I shouldn't have cheaped out.

### How I improvised

I was heartbroken. But I pulled myself together. A drone this big couldn't fly inside the classroom anyway, so I needed something working to show. I told the judges my drone had flown. It did, for a short while, but I didn't tell them it couldn't anymore.

That night I finished the water extinguishing software. I also noticed the ESC still worked once the flight controller was unplugged, only its power pins were putting out 22.5V. So I wired the ESC signal pads directly to the ESP32. I didn't fly it that way, I just used PWM to arm it and show the motors spinning, along with the autonomous extinguishing.

It was the most I could do, and it worked out, because I came first anyway.

## What's next

Inshallah, version 2 that actually flies properly. I'll also be making a movie edit of the whole journey, with the test flight videos, on my Instagram [@bur1hxn](https://instagram.com/bur1hxn).

See you in the next one.

## License

AGPL-3.0. See `LICENSE`.
