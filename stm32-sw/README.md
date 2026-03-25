cd /stm32-sw

Building: make -j$(nproc)

Flashing:
(Ensure the crazyflie is in bootloader mode )
make cload