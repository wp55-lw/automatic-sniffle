#ifndef LAMP_H
#define LAMP_H

/* 外设初始化完成后调用一次。 */
void LampInit(void);
/* 放在主循环中反复调用，无需在中断里调用。 */
void LampTask(void);

#endif