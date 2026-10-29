# NUCLEO-F446RE ADCS test bridge

The laptop visualizer sends 40-byte attitude frames through the ST-LINK USB virtual COM port (USART2 PA2/PA3, 115200 8N1). This firmware checks sync and CRC, then serves the latest frame as an SPI1 slave (mode 0, 8-bit, MSB first) to the main CubeSat board. Bit 0 of byte 36 marks a packet stale after 250 ms without a valid serial frame; the CRC is recalculated.

Connect F446RE PA4 NSS to main PA4 CS, PA5 SCK to main PA5 SCK, F446RE PA6 MISO to main PA6 MISO, F446RE PA7 MOSI to main PA7 MOSI, and GND to GND. Both boards use 3.3 V logic. The SPI master must clock exactly 40 bytes under one CS assertion and leave at least 1 ms between transactions so the slave can rearm DMA.

Build with `cmake --preset Debug` and `cmake --build --preset Debug`. Set `STM32_CUBE_F4_ROOT` if STM32CubeF4 V1.28.3 is installed elsewhere. Flash `build/Debug/adcs_f446re` with an ST-LINK tool.

For the end-to-end test, flash the F446RE and main board, run `pnpm dev` in `cubesat-simulator`, open the local page in a browser with Web Serial support, click **Connect serial**, and choose the Nucleo ST-LINK virtual COM port. The page sends its animated roll frame whenever a serial write is available. The main board polls SPI every 10 ms. Disconnecting serial should cause stale status after 250 ms; the main board then clears its ADCS sample mailbox.

Run the host packet/parser test with `mkdir -p build/host` followed by `cc -std=c11 -ICore/Inc Core/Src/adcs_frame.c tests/frame_protocol_test.c -lm -o build/host/frame_protocol_test` and `build/host/frame_protocol_test`.

This standalone target does not use the IMU or Kalman filter from the separate `KalmanFilter` project. Its PA5/PA6 SPI allocation would conflict with those functions in that project.
