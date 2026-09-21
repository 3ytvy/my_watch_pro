#ifndef __GYRO_REMOTE_H
#define __GYRO_REMOTE_H


void GyroRemote_Page(void *argument);    // 遥控页任务

void GyroRemote_OnPreempt(void);   /* 让位：被别的页面顶替前调用 */
void GyroRemote_OnResume(void);    /* 归位：被顶替结束后调用 */


#endif