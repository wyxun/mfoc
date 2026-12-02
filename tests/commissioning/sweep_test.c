#include "mfoc_comm_sweep.h"
#include <assert.h>

static unsigned starts, stops, polls;
static mfoc_result_t stop_result;
mfoc_result_t mfoc_motor_Stop(mfoc_motor_t *m)
{
    ++stops;
    m->state = stop_result == MFOC_RESULT_OK ? MFOC_MOTOR_IDLE : MFOC_MOTOR_FAULT;
    return stop_result;
}
mfoc_result_t mfoc_motor_Run(mfoc_motor_t *m)
{
    assert(m->state == MFOC_MOTOR_RUNNING);
    ++polls;
    return MFOC_RESULT_OK;
}
mfoc_result_t mfoc_motor_OpenLoopStart(mfoc_motor_t *m, mfoc_scalar_t speed,
                                       mfoc_scalar_t id)
{
    assert(m->state == MFOC_MOTOR_IDLE && id > 0);
    assert((starts == 0) == (speed > 0));
    m->hold_active = true;
    m->openloop_active = true;
    m->fixed_id = id;
    m->openloop.target = speed > 0 ? 1 : -1;
    ++m->hold_started;
    m->state = MFOC_MOTOR_RUNNING;
    ++starts;
    return MFOC_RESULT_OK;
}
static void settled(mfoc_motor_t *m)
{
    m->hold_active = false;
    m->openloop.delta = m->openloop.target;
    m->openloop.mode = MFOC_OPENLOOP_ROTATE;
}
int main(void)
{
    mfoc_motor_t m = {.state = MFOC_MOTOR_IDLE};
    mfoc_comm_sweep_t s = {0};
    const mfoc_comm_sweep_cfg_t cfg = {.speed = MFOC_SCALAR(.025f),
        .id = MFOC_SCALAR(.04f), .timeout_ticks = 1000};
    assert(mfoc_comm_SweepBegin(&s,&m,&cfg,0,false) == MFOC_RESULT_SAFETY);
    assert(starts == 0);
    assert(mfoc_comm_SweepBegin(&s,&m,&cfg,0,true) == MFOC_RESULT_OK);
    assert(!mfoc_comm_SweepReference(&s,&(mfoc_angle_t){0}));
    assert(mfoc_comm_SweepPoll(&s,1,true,false,true) == MFOC_RESULT_OK);
    assert(stops == 0);
    settled(&m);
    assert(mfoc_comm_SweepReference(&s,&(mfoc_angle_t){0}));
    assert(mfoc_comm_SweepPoll(&s,2,true,false,true) == MFOC_RESULT_OK);
    assert(stops == 1 && starts == 1);
    assert(mfoc_comm_SweepPoll(&s,3,false,false,true) == MFOC_RESULT_OK);
    assert(starts == 1);
    assert(mfoc_comm_SweepPoll(&s,4,false,true,true) == MFOC_RESULT_OK);
    assert(starts == 2);
    settled(&m);
    assert(mfoc_comm_SweepPoll(&s,5,true,false,true) == MFOC_RESULT_OK);
    assert(mfoc_comm_SweepPoll(&s,6,false,true,true) == MFOC_RESULT_OK);
    assert(s.phase == MFOC_COMM_SWEEP_DONE && starts == 2 && stops == 2);
    starts = 0;
    assert(mfoc_comm_SweepBegin(&s,&m,&cfg,10,true) == MFOC_RESULT_OK);
    assert(mfoc_comm_SweepPoll(&s,11,false,false,false) == MFOC_RESULT_SAFETY);
    assert(s.reason == MFOC_COMM_SAMPLE && stops == 3);
    starts = 0;
    assert(mfoc_comm_SweepBegin(&s,&m,&cfg,20,true) == MFOC_RESULT_OK);
    settled(&m);
    m.openloop.delta = ++m.openloop.target; /* Different speed on the same tick. */
    assert(!mfoc_comm_SweepReference(&s, &(mfoc_angle_t){0}));
    --m.openloop.target;
    m.openloop.delta = m.openloop.target;
    ++m.fixed_id; /* Different hold current with identical speed. */
    assert(!mfoc_comm_SweepReference(&s, &(mfoc_angle_t){0}));
    m.fixed_id = cfg.id;
    ++m.hold_started; /* External stop/restart between foreground polls. */
    assert(!mfoc_comm_SweepReference(&s, &(mfoc_angle_t){0}));
    assert(mfoc_comm_SweepPoll(&s, 21, true, false, true) == MFOC_RESULT_SAFETY);
    starts = 0;
    assert(mfoc_comm_SweepBegin(&s,&m,&cfg,20,true) == MFOC_RESULT_OK);
    stop_result = MFOC_RESULT_IO;
    assert(mfoc_comm_SweepPoll(&s,1020,false,false,true) == MFOC_RESULT_IO);
    assert(s.reason == MFOC_COMM_TIMEOUT && s.stop_result == MFOC_RESULT_IO);
    return 0;
}
