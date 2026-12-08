#include "axle_encoder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
    assert(fabsf(axle_encoder_degrees(440, 440, 1, 1, 1) - 360.0f) < 0.001f);
    assert(fabsf(axle_encoder_degrees(440, 440, 10, 20, 1) - 180.0f) < 0.001f);
    assert(fabsf(axle_encoder_degrees(-880, 440, 10, 20, 1) + 360.0f) < 0.001f);
    assert(fabsf(axle_encoder_degrees(880, 440, 10, 20, -1) + 360.0f) < 0.001f);

    /* Un solo canal: el PCNT solo sube y el sentido lo pone la orden. */
    axle_sense_t s = {0};
    assert(axle_sense_update(&s, 100) == 100);          /* a mano, sin orden: avance */
    axle_sense_set_dir(&s, 150, -1);                    /* lo previo cuenta como avance */
    assert(axle_sense_update(&s, 150) == 150);
    assert(axle_sense_update(&s, 190) == 110);          /* reversa resta */
    axle_sense_set_dir(&s, 200, 0);                     /* sin orden: conserva reversa */
    assert(axle_sense_update(&s, 210) == 90);
    axle_sense_set_dir(&s, 210, 1);
    assert(axle_sense_update(&s, 230) == 110);
    assert(axle_encoder_degrees(10, 440, 0, 20, 1) == 0);
    puts("PASS: encoder A/B y relación de engranajes");
    return 0;
}
