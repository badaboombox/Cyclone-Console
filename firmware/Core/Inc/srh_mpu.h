/* Cyclone Console - memory protection unit: cache rules per memory, and the stack guard. See srh_mpu.c. */
#ifndef SRH_MPU_H
#define SRH_MPU_H

void SrhMpu_Init(void);           /* before the data cache goes on */
void SrhMpu_CachePsram(void);     /* PSRAM reads through the cache; after the PSRAM boot test */

#endif /* SRH_MPU_H */
