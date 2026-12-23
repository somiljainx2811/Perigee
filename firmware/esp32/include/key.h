// Perigee: pre-shared command-authentication key. MUST match the ground station (FswParams::key / GroundStation::key).
// The value below is the public development key shipped with the project: replace it before any real use,
// and do not commit the production key to version control.
#pragma once
#include <stdint.h>
static const uint8_t kPerigeeKey[32] = {'P', 'E', 'R', 'I', 'G', 'E', 'E', '-', 'D', 'E', 'V', '-', 'K', 'E', 'Y', '-',
                                        'C', 'H', 'A', 'N', 'G', 'E', '-', 'M', 'E', '-', '0', '0', '0', '0', '0', '1'};
