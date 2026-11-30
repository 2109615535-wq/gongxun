#define main static_regression_main
#include "test_static.c"
#undef main

static void set_recording(unsigned id, unsigned enabled)
{
    char line[48];
    const int size = snprintf(line,sizeof(line),"C1,%u,H,%u",id,enabled);
    snprintf(line+size,sizeof(line)-(unsigned)size,"*%04X\n",VSP_Crc16((const uint8_t *)line,(uint16_t)size));
    reset_wire();
    command(line);
    expect_ack(id,0,step);
}

static void sample(uint32_t at, float yaw, const int32_t delta[4], bool imu_valid)
{
    Encoder_t *const wheels[] = {&encoder1,&encoder2,&encoder3,&encoder4};
    unsigned i;
    tick = at;
    if (imu_valid) imu_sample(yaw);
    for (i=0;i<4;++i) {
        wheels[i]->last_tick = tick;
        wheels[i]->count += delta[i];
    }
    position_encoder();
}

int main(void)
{
    const int32_t stop[4] = {0,0,0,0};
    const int32_t motion[4] = {-27,40,67,-44};
    const int32_t straight[4] = {400,400,400,400};
    const int32_t overflow[4] = {40000,0,0,0};
    int64_t counts[4] = {0};
    WireFrame meta, chunk;
    uint32_t first;
    unsigned i;
    tick = 1000;
    Motor_Init();
    assert(faraway_init());
    imu_sample(359.0f);
    position_encoder_init();
    field_map_correct_pose(200,100,angle_body);
    set_recording(101,1);
    assert(heading_log.active && !heading_log.has_sample);
    assert(field_map.robot.x==200 && field_map.robot.y==100);

    first = tick + 20U;
    sample(first,359.0f,stop,true);
    assert(heading_at(0)->flags==(HEADING_BASELINE|HEADING_IMU_VALID));
    sample(first+20,1.0f,motion,true);
    assert(heading_at(1)->yaw_cdeg==200);
    for (i=0;i<4;++i) assert(heading_at(1)->wheel_delta[i]==motion[i]);
    heading_log_event(tick,HEADING_VISION_FIX);
    sample(first+40,359.0f,straight,true);
    assert(heading_at(3)->yaw_cdeg==0);
    position_encoder();
    assert(heading_log.count==4);

    sample(first+100,359.0f,overflow,true);
    assert(heading_log.missing==2 && (heading_at(4)->flags&HEADING_DELTA_LOST));
    assert(heading_at(4)->flags&HEADING_TIME_GAP);
    sample(first+520,0,straight,false);
    assert(!field_map.heading_valid && !(heading_at(5)->flags&HEADING_IMU_VALID));
    assert(heading_at(5)->wheel_delta[0]==400);
    position_encoder_init();
    assert(heading_at(6)->flags==HEADING_RESET);

    Motor_SetDriveEnabled(1);
    set_recording(102,0);
    assert(!heading_log.active && Motor_DriveEnabled());
    reset_wire();
    command("HREAD,101,0\n");
    for (i=0;i<12;++i) { tick+=20;faraway_report();drain(); }
    assert(!wire_find(wire,wire_size,U5_HEADING_CHUNK,&chunk));
    Motor_SetDriveEnabled(0);
    reset_wire();
    encoder1.speed = 20000;
    for (i=0;i<12;++i) { tick+=20;faraway_report();drain(); }
    assert(!wire_find(wire,wire_size,U5_HEADING_CHUNK,&chunk));
    encoder1.speed = 0;
    command("HRUN?\n");
    for (i=0;i<16;++i) { tick+=20;faraway_report();drain(); }
    assert(wire_find(wire,wire_size,U5_HEADING_META,&meta));
    assert(wire_find(wire,wire_size,U5_HEADING_CHUNK,&chunk));
    assert(wire_u32(meta.payload)==101 && wire_u16(meta.payload+20)==7);
    assert(wire_u32(chunk.payload)==101 && chunk.payload[6]==7);
    assert((int16_t)wire_u16(chunk.payload+7+16+4)==-27);
    wire_vector("HEADING_META",wire,wire_size);

    set_recording(103,1);
    for (i=0;i<HEADING_CAPACITY+3U;++i) {
        tick+=20;
        heading_log_sample(tick,counts,0,true);
    }
    assert(heading_log.count==HEADING_CAPACITY && heading_log.dropped==3);
    assert(heading_at(0)->flags==(HEADING_BASELINE|HEADING_IMU_VALID));
    set_recording(104,0);
    puts("PASS: 20 ms signed encoder samples, aligned IMU across zero and dropout, pose/vision events, parked download, both banks and capacity overflow");
    return 0;
}

