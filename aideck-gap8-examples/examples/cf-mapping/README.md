GAP8 Build and flash

Inside of /aideck-gap8-examples 



BUILD: sudo docker run --rm -v ${PWD}:/module --privileged bitcraze/aideck tools/build/make-example examples/cf-mapping clean all


flash:  cfloader flash examples/cf-mapping/BUILD/GAP8_V2/GCC_RISCV_FREERTOS/target.board.devices.flash.img deck-bcAI:gap8-fw -w radio://0/80/2M/E7E7E7E7E7