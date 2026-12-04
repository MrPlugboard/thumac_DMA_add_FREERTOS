#include <assert.h>
#include <math.h>
#include "rand_rgrsp_aoa_meas.h"

int main(void)
{
    uwb_config_t calibration = {0};
    int i;
    for (i = 0; i < 360; ++i) calibration.aoa[i] = (float)i - 180.0f;
    assert(fabs(rand_rgrsp_remap_azimuth(179.5, &calibration) + 179.5) < 0.01);
    assert(fabs(rand_rgrsp_remap_azimuth(-180.5, &calibration) + 179.5) < 0.01);
    assert(fabs(rand_rgrsp_remap_azimuth(180.5, &calibration) - 179.5) < 0.01);
    return 0;
}
