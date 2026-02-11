/*
 * 概要：協調スケジューラの実装
 * ISR内でtickカウンタをインクリメントし、メインループで各タスクをディスパッチする
 */

#include <Arduino.h>
#include "scheduler.h"

/******************************************************************/
/* Definitions                                                    */
/******************************************************************/
/***********************************/
/* Local definitions               */
/***********************************/

/***********************************/
/* Local Variables                 */
/***********************************/
static volatile u4 tick_count;              /* ISRでインクリメントされるカウンタ */
static volatile bool task_ready[TASK_NUM];  /* タスクのready状態 */
static u4 overrun_count[TASK_NUM];          /* オーバーラン回数(デバッグ用) */

/***********************************/
/* Global Variables                */
/***********************************/

/******************************************************************/
/* Implementation                                                 */
/******************************************************************/
/***********************************/
/* Local functions                 */
/***********************************/

/* 前方宣言：各タスク関数(実体は _main.cpp に置く) */
extern void task_soft_1ms();
extern void task_10ms();
extern void task_100ms();

/***********************************/
/* Global functions                */
/***********************************/

void scheduler_init() {
    tick_count = 0;
    for ( u1 i = 0; i < TASK_NUM; i++ ) {
        task_ready[i] = false;
        overrun_count[i] = 0;
    }
}

void scheduler_tick() {
    tick_count++;

    /* 1msタスク：毎回 */
    if ( task_ready[TASK_1MS] ) {
        overrun_count[TASK_1MS]++;
    }
    task_ready[TASK_1MS] = true;

    /* 10msタスク：10ms毎 */
    if ( tick_count % 10 == 0 ) {
        if ( task_ready[TASK_10MS] ) {
            overrun_count[TASK_10MS]++;
        }
        task_ready[TASK_10MS] = true;
    }

    /* 100msタスク：100ms毎 */
    if ( tick_count % 100 == 0 ) {
        if ( task_ready[TASK_100MS] ) {
            overrun_count[TASK_100MS]++;
        }
        task_ready[TASK_100MS] = true;
    }
}

void scheduler_dispatch() {
    /* 優先度順にディスパッチ：1ms > 10ms > 100ms */
    if ( task_ready[TASK_1MS] ) {
        task_ready[TASK_1MS] = false;
        task_soft_1ms();
    }

    if ( task_ready[TASK_10MS] ) {
        task_ready[TASK_10MS] = false;
        task_10ms();
    }

    if ( task_ready[TASK_100MS] ) {
        task_ready[TASK_100MS] = false;
        task_100ms();
    }
}

u4 scheduler_get_overrun_count( u1 task_id ) {
    if ( task_id >= TASK_NUM ) {
        return 0;
    }
    return overrun_count[task_id];
}
