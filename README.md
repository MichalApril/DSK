# STM32 Voice Control Engine for Snake Game

This project implements a **real-time, offline voice recognition system** on the STM32L476G-DISCO development board. It is designed to act as a controller for the classic "Snake" game, detecting directional commands: **UP, DOWN, LEFT, RIGHT**.

The core of the project relies on Digital Signal Processing (DSP) techniques, specifically Fast Fourier Transform (FFT) and spectrogram template matching, to process audio signals from a MEMS microphone.

## Key Features

* **Offline Processing:** No internet connection or cloud services required; all processing happens on the Cortex-M4 MCU.
* **Real-time Response:** Low-latency detection suitable for gaming control.
* **Custom DSP Algorithm:** Implements a sliding-window template matching algorithm based on frequency band energy.
* **Hardware Optimization:** Uses DMA (Direct Memory Access) and DFSDM (Digital Filter for Sigma-Delta Modulators) for efficient audio acquisition without blocking the CPU.

## Hardware & Software

* **Hardware:** [STM32L476G-DISCO](https://www.st.com/en/evaluation-tools/32l476gdiscovery.html) (Cortex-M4).
* **Microphone:** Onboard MEMS Microphone (MP34DT01).
* **IDE:** STM32CubeIDE.
* **Libraries:** * STM32 HAL (Hardware Abstraction Layer).
    * **ARM CMSIS-DSP** (for efficient FFT calculations).

