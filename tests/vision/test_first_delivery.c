#define main static_regression_main
#define FD_REAL_UART6
#include "test_static.c"
#undef main

/* Exercise the real USART6 decoder alongside the existing USART5 fixture. */
#define rx_byte vision_rx_byte
#define rx_head vision_rx_head
#define rx_tail vision_rx_tail
#define rx_fault vision_rx_fault
#define opened vision_opened
#include "../../../project/Core/Src/vision.c"
#undef opened
#undef rx_fault
#undef rx_tail
#undef rx_head
#undef rx_byte
UART_HandleTypeDef huart6={USART6};

static unsigned fd_test_frame;
#define FD_TEST_INSERT_TRAVEL_CM 36.0f

static void fd_test_pose(float x,float y,float yaw)
{
    const float rad=yaw*FD_RAD;
    tick+=40;
    imu_sample(fmodf(yaw+360,360));
    angle_body=angle_imu=rad;
    encoder1.last_tick=encoder2.last_tick=encoder3.last_tick=encoder4.last_tick=tick;
    field_map_record(tick,x-FIELD_START_X_CM-translation_x,y-FIELD_START_Y_CM-translation_y,rad);
}

static void fd_camera(VisionObservation *o,uint8_t count)
{
    memset(o,0,sizeof(*o));
    o->available=o->fresh=1;
    o->updated_ms=tick;
    o->frame_id=++fd_test_frame;
    o->count=count;
    o->status=count?VISION_OBS_OK:VISION_OBS_EMPTY;
}
static void fd_item(VisionObservation *o,unsigned i,VisionKind kind,float x,float y,uint8_t roi)
{
    VisionObject *v=&o->objects[i];
    FdPoint p=fd_body((FdPoint){x,y},fd_car(),field_map.robot.yaw);
    p.y-=FIELD_VISION_Y_CM;
    v->kind=kind; v->in_roi=roi;
    v->position_present=v->angle_present=1;
    v->x_mm=(int32_t)lroundf(10*p.x);
    v->y_mm=(int32_t)lroundf(10*p.y);
    v->angle=atan2f(p.x,p.y)/FD_RAD;
    v->distance_mm=(int32_t)lroundf(10*hypotf(p.x,p.y));
}
static void fd_lower_green(void)
{
    fd_camera(&vision.lower,1);
    vision.lower.objects[0].kind=VISION_GREEN;
    vision.lower.objects[0].in_roi=1;
}
static float gx(void) { return RETURN_TEAM==VISION_RED?135:165; }
static float gy(void) { return RETURN_TEAM==VISION_RED?232:68; }
static float yard_yaw(void) { return RETURN_TEAM==VISION_RED?180:0; }
static float dock_yaw(void) { return RETURN_TEAM==VISION_RED?0:180; }
static float outward(void) { return RETURN_TEAM==VISION_RED?-1:1; }

static void fd_start_fixture(void)
{
    key_press(key4_Pin);
    memset(&vision,0,sizeof(vision));
    vision.connected=1;
    encoder1.speed=encoder2.speed=encoder3.speed=encoder4.speed=0;
    tick+=20;
    field_map_reset(tick);
    fd_test_pose(gx(),150,0);
    fd_camera(&vision.upper,0);
    fd_camera(&vision.lower,0);
    key_press(key3_Pin);
    assert(step==FD_START_CENTER && mission.source==HUI_KEY_PHYSICAL && hui_log.schema==3);
    assert(Key_Press(KEY_3)==HUI_START_BUSY && Key_Press(KEY_1)==HUI_START_BUSY &&
           Key_Press(KEY_2)==HUI_START_BUSY && !task_goto_start(200,200,20));
    assert(servo_angle==FD_EMPTY_CLAW_DEG);
    stopped();
}
static void fd_fixture(void)
{
    fd_start_fixture();
    /* Start pickup-specific cases after the opening manoeuvre. */
    fd_state(FD_INIT,FD_START_DONE);
}

static void fd_wait_for_grip_recheck(void)
{
    const int angle=mission.target_kind==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG;
    FdPoint just_before;
    float heading;
    assert(mission.stage==FD_LOAD && mission.grip_pending && !mission.loaded &&
           !mission.dock_active && servo_angle==angle && Servo_GetAngle()==angle);
    stopped();
    tick=mission.grip_started+FD_GRIP_WAIT_MS-1U;
    imu_sample(fmodf(angle_imu/FD_RAD+360,360));
    encoder1.last_tick=encoder2.last_tick=encoder3.last_tick=encoder4.last_tick=tick;
    move();
    assert(mission.stage==FD_LOAD && mission.grip_pending && !mission.loaded &&
           !mission.dock_active && servo_angle==angle);
    stopped();
    ++tick; move();
    assert(mission.stage==FD_LOAD && mission.grip_pending && !mission.loaded &&
           mission.reason==FD_GRIP_BACK && !mission.dock_active &&
           body_motion.target_forward==-FD_RETREAT_SPEED_CM_S && servo_angle==angle);
    heading=mission.retreat_yaw/FD_RAD;
    just_before=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-(FD_GRIP_BACK_CM-.1f));
    fd_test_pose(just_before.x,just_before.y,heading);
    move();
    assert(mission.reason==FD_GRIP_BACK && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
}

static void fd_finish_grip_wait(void)
{
    fd_wait_for_grip_recheck();
    fd_lower_green();
    vision.lower.objects[0].kind=mission.target_kind;
    move();
    assert(mission.stage==FD_ALIGN && !mission.grip_pending && mission.loaded &&
           mission.dock_active && servo_angle==FD_LOADED_CLAW_DEG);
}

static void fd_regular_load(void)
{
    fd_fixture();
    field_material_map.count=2; field_material_map.first_current=2;
    field_material_map.points[0]=(FieldMaterial){gx()+5,172,VISION_ORANGE,0,0};
    field_material_map.points[1]=(FieldMaterial){gx(),215,VISION_GREEN,0,0};
    move(); assert(step==fd_public_stage(FD_SELECT));
    move(); assert(step==fd_public_stage(FD_APPROACH) && mission.selected.y==215);
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_ORANGE,gx()+15,172,0);
    fd_item(&vision.upper,1,VISION_GREEN,gx(),215,0);
    move(); assert(step==fd_public_stage(FD_CHASE));
    vision.lower.age_ms=FD_LOWER_AGE_MS;
    move(); assert(mission.chase_forward && body_motion.target_forward==50 && servo_angle==FD_EMPTY_CLAW_DEG);
    ++tick;
    move(); stopped();
    assert(step==fd_public_stage(FD_CHASE) && mission.reason==FD_LOWER_WAIT);
    fd_camera(&vision.lower,0);
    move(); assert(step==fd_public_stage(FD_CHASE) && mission.chase_forward);
    fd_test_pose(gx(),187,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,gx(),215,0);
    encoder1.speed=9000;
    move();
    assert(step==fd_public_stage(FD_CHASE) && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    encoder1.speed=0;
    fd_test_pose(gx(),192,0);
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,VISION_GREEN,gx(),215,0);
    move();
    assert(step==204 && !mission.loaded && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_finish_grip_wait();
    assert(step==fd_public_stage(FD_ALIGN) && task_info.held_kind==VISION_GREEN && servo_angle==FD_LOADED_CLAW_DEG);
    assert(mission.dock_active && !hui_ku_controls());
    assert(field_material_map.count==1 && field_material_map.first_current==1 &&
           field_material_map.points[0].kind==VISION_ORANGE);
}

static void fd_pickup_clears_green_memory(void)
{
    const float x=gx(),y=215;
    FieldPose exposure;
    uint32_t picked_at;
    fd_fixture();
    fd_test_pose(x,150,0);
    exposure=field_map.robot;
    mission.stage=FD_LOAD; step=fd_public_stage(mission.stage);
    mission.selected=(FdPoint){x,y};
    mission.target_lock=(FdPickupTarget){{x,y},7};
    field_material_map.count=4; field_material_map.first_current=2;
    field_material_map.points[0]=(FieldMaterial){x,y,VISION_GREEN,0,7};
    field_material_map.points[1]=(FieldMaterial){x+2,y,VISION_GREEN,0,8};
    field_material_map.points[2]=(FieldMaterial){x+8,y,VISION_GREEN,0,7};
    field_material_map.points[3]=(FieldMaterial){x+20,183,VISION_ORANGE,0,0};
    fd_camera(&vision.upper,0); fd_lower_green();
    move();
    assert(field_material_map.count==4);
    fd_finish_grip_wait();
    picked_at=tick;
    assert(step==fd_public_stage(FD_ALIGN) && servo_angle==FD_LOADED_CLAW_DEG);
    assert(field_material_map.count==2 && field_material_map.first_current==1 &&
           field_material_map.points[0].track_id==8 &&
           field_material_map.points[1].kind==VISION_ORANGE);

    fd_camera(&vision.upper,3);
    fd_item(&vision.upper,0,VISION_GREEN,x,y,0);
    fd_item(&vision.upper,1,VISION_GREEN,x+2,y,0);
    fd_item(&vision.upper,2,VISION_ORANGE,x+20,183,0);
    field_map.points[0].present=field_map.points[1].present=1;
    field_map.points[0].track_id=7; field_map.points[1].track_id=8;
    refresh_materials(&vision.upper,&exposure);
    assert(field_material_map.count==2 && field_material_map.points[0].track_id==8);
    key_press(key4_Pin);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    key_press(key3_Pin);
    fd_state(FD_INIT,FD_START_DONE);
    fd_test_pose(x,150,0); fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); move();
    assert(step==fd_public_stage(FD_APPROACH) && mission.selected.x==x+2);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_GREEN,x,y,0);
    exposure.tick=picked_at+1U;
    refresh_materials(&vision.upper,&exposure);
    assert(field_material_map.count==1 && field_material_map.points[0].track_id==7);
    puts("PASS: pickup removes only the selected green, delayed frames cannot restore it, next KEY3 chooses the neighbour");
}

static void fd_two_at_pickup(void)
{
    fd_fixture();
    mission.stage=FD_LOAD; step=fd_public_stage(mission.stage);
    fd_camera(&vision.lower,2);
    vision.lower.objects[0].kind=vision.lower.objects[1].kind=VISION_GREEN;
    vision.lower.objects[0].in_roi=vision.lower.objects[1].in_roi=1;
    move();
    assert(step==fd_public_stage(FD_LOAD) && !mission.loaded && servo_angle==FD_EMPTY_CLAW_DEG && !task_info.inside_frames);
    fd_lower_green(); first_delivery_observe_lower();
    fd_camera(&vision.lower,2);
    vision.lower.objects[0].kind=vision.lower.objects[1].kind=VISION_GREEN;
    vision.lower.objects[0].in_roi=vision.lower.objects[1].in_roi=1;
    move();
    assert(step==fd_public_stage(FD_LOAD) && mission.grip_pending && !mission.loaded &&
           servo_angle==FD_LOADED_CLAW_DEG && task_info.inside_frames==1);
    fd_finish_grip_wait();
    puts("PASS: first trip only counts a single green observation as a qualifying grip");
}

static void fd_grip_wait_requires_fresh_lower(void)
{
    fd_fixture();
    mission.stage=FD_LOAD; step=fd_public_stage(mission.stage);
    fd_lower_green(); move();
    assert(mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    vision.lower.available=0;
    fd_finish_grip_wait();
    assert(mission.lower_ready && mission.loaded);

    fd_fixture();
    mission.stage=FD_LOAD; step=fd_public_stage(mission.stage);
    fd_lower_green(); move();
    assert(mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    tick=mission.grip_started+FD_GRIP_WAIT_MS-40U;
    fd_test_pose(gx(),150,0); move();
    assert(step==fd_public_stage(FD_LOAD) && mission.reason==FD_GRIP_BACK && Motor_DriveEnabled());
    key_press(key4_Pin);
    assert(step==0 && !mission.owns && servo_angle==50 && mission.outcome==FD_INTERRUPTED);
    tick+=FD_GRIP_WAIT_MS; move(); stopped();
    assert(!mission.dock_active);
    puts("PASS: waits 300 ms, accepts new evidence before 5 cm, and KEY4 interrupts the reverse");
}

static void fd_grip_recheck_empty(void)
{
    fd_fixture();
    mission.stage=FD_LOAD; step=fd_public_stage(mission.stage);
    fd_lower_green(); move();
    fd_wait_for_grip_recheck();
    fd_test_pose(gx(),150-FD_GRIP_BACK_CM-.05f,0); fd_camera(&vision.lower,0); move(); stopped();
    assert(mission.reason==FD_GRIP_BACK_SETTLE && task_info.outside_frames==1);
    move(); stopped(); /* Same encoder sample cannot prove the wheels have stopped. */
    fd_test_pose(gx(),150-FD_GRIP_BACK_CM-.05f,0); encoder1.speed=10000; move(); stopped();
    assert(mission.reason==FD_GRIP_BACK_SETTLE && mission.grip_pending);
    encoder1.speed=0;
    fd_test_pose(gx(),150-FD_GRIP_BACK_CM-.05f,0); move();
    assert(step==111 && !mission.grip_pending && !mission.loaded &&
           servo_angle==FD_EMPTY_CLAW_DEG && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    puts("PASS: no positive frame at wheel stop immediately releases the claw and backs up in 111");
}

static void fd_dock_camera(float y,float heading,uint8_t with_blue)
{
    const float goal_zone=RETURN_TEAM==VISION_RED?282:18;
    fd_test_pose(gx(),y,heading);
    fd_camera(&vision.upper,with_blue?3:2);
    fd_item(&vision.upper,0,mission.zone_kind,gx(),goal_zone,0);
    fd_item(&vision.upper,1,RETURN_TEAM==VISION_RED?VISION_RED_CASUALTY_ZONE:VISION_BLUE_CASUALTY_ZONE,
            RETURN_TEAM==VISION_RED?165:135,goal_zone,0);
    if (with_blue) fd_item(&vision.upper,2,VISION_BLUE,gx(),gy()-45*outward(),0);
    fd_lower_green();
}

static void fd_map_blue(FdPoint p)
{
    assert(field_material_map.count<FIELD_TRACK_CAPACITY);
    field_material_map.points[field_material_map.count++]=(FieldMaterial){p.x,p.y,VISION_BLUE,0,0};
    field_material_map.first_current=field_material_map.count;
}

static void fd_return_detour_speed(void)
{
    float forward=0,right=-50,turn=20;
    const FdPoint block={(265+gx())*.5f,gy()};
    fd_regular_load();
    fd_test_pose(265,gy(),0);
    field_material_map.count=field_material_map.first_current=4;
    for (unsigned i=0;i<4;++i)
        field_material_map.points[i]=(FieldMaterial){block.x,block.y,(VisionKind)(VISION_GREEN+i),0,0};
    fd_camera(&vision.upper,0); mission.now=tick; fd_upper();
    assert(fd_filter_home(HUI_SEEK,&forward,&right,&turn) && mission.route==FD_DIRECT);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_BLUE,block.x,block.y,0); fd_upper();
    assert(fd_filter_home(HUI_SEEK,&forward,&right,&turn));
    assert(mission.route==FD_LEFT || mission.route==FD_RIGHT);
    assert(fabsf(hypotf(forward,right)-75)<.01f && turn==0);
    puts("PASS: KEY3 return ignores historical blocks of all four colors and detours around live blue");
}

static void fd_blue_pickup_clearance(void)
{
    const FdPoint here={150,150},goal={150,200};
    const FdPoint near_endpoint={153.5f,198.7f};
    fd_fixture();
    fd_test_pose(here.x,here.y,0);
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
    fd_item(&vision.upper,1,VISION_BLUE,near_endpoint.x,near_endpoint.y,0);
    mission.now=tick; fd_upper();
    const VisionObject *target=&vision.upper.objects[0];
    assert(fd_route(here,goal,0,target,0).mode==FD_DIRECT);
    assert(!fd_pickup_blockers(here,goal,VISION_ORANGE,target,NULL));
    assert(fd_block_progress(here,goal,(FdPoint){151,175},VISION_BLUE)!=FLT_MAX);
    assert(fd_block_progress(here,goal,(FdPoint){151.01f,175},VISION_BLUE)==FLT_MAX);

    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
    fd_item(&vision.upper,1,VISION_GREEN,near_endpoint.x,near_endpoint.y,0);
    fd_upper();
    assert(fd_block_in_segment(here,goal,0,target) && mission.block_kind==VISION_GREEN);
    assert(fd_pickup_blockers(here,goal,VISION_ORANGE,target,NULL)==1);
    puts("PASS: the blue pickup radius is 1 cm and the green pickup radius remains 5 cm");
}

static void fd_return_goal_margin(void)
{
    const uint8_t red=RETURN_TEAM==VISION_RED;
    const float x=red?140.795f:159.205f,y=red?149.5854f:150.4146f;
    const float yaw=23.9202f+(red?180:0);
    FdPoint d;
    float forward,right,turn=20,scale;
    FdPoint beyond,side;
    fd_fixture();
    fd_test_pose(x,y,yaw);
    d=fd_body(mission.goal,fd_car(),field_map.robot.yaw);
    scale=50/hypotf(d.x,d.y); forward=d.y*scale; right=d.x*scale;
    /* Beyond the 1 cm blue clearance at the goal, within reach of the extended leg. */
    beyond=fd_at(mission.goal,field_map.robot.yaw,right*4.7f/50,forward*4.7f/50);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_BLUE,beyond.x,beyond.y,0);
    mission.now=tick; fd_upper();
    assert(!fd_leg(fd_car(),mission.goal,1,field_map.robot.yaw,0,NULL));
    assert(fd_filter_home(HUI_SEEK,&forward,&right,&turn) && mission.route==FD_DIRECT);
    side=fd_at(fd_car(),field_map.robot.yaw,9,0);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_BLUE,side.x,side.y,0); fd_upper();
    forward=0; right=40; turn=0;
    assert(!fd_filter_home(HUI_SEEK,&forward,&right,&turn) && mission.route==FD_DIRECT && mission.block_found);
    puts("PASS: logged 206 route ends at the bay waypoint; a blocker on the 0.25 s motion still stops it");
}

static void fd_terminal_turn_at_bay_edge(void)
{
    const uint8_t red=RETURN_TEAM==VISION_RED;
    const float x=red?136.56128f:163.43872f,y=red?235.71751f:64.28249f;
    const float yaw=red?9.84f:-170.16f;
    float forward=0,right=0,turn=-55;
    fd_fixture();
    fd_test_pose(x,y,yaw);
    assert(fd_filter_home(HUI_ALIGN,&forward,&right,&turn) && turn==-55);
    turn=90;
    assert(fd_filter_home(HUI_REACQUIRE,&forward,&right,&turn) && turn==90);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_BLUE,x,y,0);
    mission.now=tick; fd_upper();
    turn=-55;
    assert(!fd_filter_home(HUI_ALIGN,&forward,&right,&turn) && mission.block_found);
    puts("PASS: bay-edge pose can align or scan; a direct blocker still stops alignment");
}
static void fd_dock_arrival(void)
{
    unsigned i;
    fd_regular_load();
    for (i=0;i<18 && hui_ku_stage()!=HUI_COMPLETE;++i) {
        fd_dock_camera(gy(),dock_yaw(),0);
        hui_ku_update_embedded(NULL);
        assert(step==fd_public_stage(FD_ALIGN));
    }
    assert(hui_ku_stage()==HUI_COMPLETE);
}

static void fd_dock_center_sample(float dx,float dy,float angle_offset)
{
    const float x=gx()+dx,y=gy()+dy*outward();
    const float zone_y=RETURN_TEAM==VISION_RED?282:18;
    const float heading=atan2f(gx()-x,zone_y-y)/FD_RAD-angle_offset;
    fd_test_pose(x,y,heading);
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,mission.zone_kind,gx(),zone_y,0);
}

static void fd_return_from_logged_bay_pose(void)
{
    const float dx=4.6326f*outward();
    FdPoint velocity;
    fd_regular_load();
    fd_dock_center_sample(dx,-4.7831f,-13.16f*outward());
    move();
    assert(step==fd_public_stage(FD_ALIGN) && hui_ku_stage()==HUI_VISUAL && mission.route==FD_DIRECT);
    assert(!mission.waiting && Motor_DriveEnabled());
    velocity=fd_at((FdPoint){0,0},field_map.robot.yaw,body_motion.target_right,body_motion.target_forward);
    assert(velocity.y*outward()>0 && velocity.x*dx<0);
    puts("PASS: KEY3 can drive out from the position that previously triggered the expanded bay boundary");
}

static void fd_wire_log(const char *label);
static void fd_assert_insert_wheels(float correction);

static void fd_dock_fix_field_bounds(void)
{
    const HuiKuZone zone=hui_ku_zone(0);
    const float x=zone.gx,y=zone.gy+130.0f*outward();
    const float dy=-110.0f*outward();

    fd_regular_load();
    fd_test_pose(x,y,dock_yaw());
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,zone.kind,zone.zx+x+1.0f,zone.zy,0);
    move();
    assert(step==206 && run.obs_reason==REASON_OUTLIER && hui_ku_stage()==HUI_SEEK);
    assert(!run.has_reference && !run.fixes && run.rejected==1);
    assert(fd_dist(fd_car(),(FdPoint){x,y})<.01f);

    fd_test_pose(x,y,dock_yaw());
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,zone.kind,zone.zx,zone.zy-dy,0);
    move();
    assert(step==206 && Motor_DriveEnabled() && run.obs_reason==REASON_FIX);
    assert(run.fixes==1 && run.has_reference && hui_ku_stage()==HUI_VISUAL);
    assert(fd_dist(fd_car(),(FdPoint){x,y+dy})<.01f);
    key_press(key4_Pin); stopped();
    puts("PASS: KEY3 rejects an out-of-field pose and accepts a 110 cm in-field visual fix");
}

static void fd_dock_handoff(uint8_t with_vision)
{
    const HuiKuZone zone=hui_ku_zone(0);
    FdPoint here;
    float bearing, target_imu;
    fd_regular_load();
    fd_dock_center_sample(3,3,9);
    if (!with_vision) fd_camera(&vision.upper,0);
    move();
    assert(step==fd_public_stage(FD_ALIGN) && hui_ku_stage()==(with_vision?HUI_VISUAL:HUI_SEEK) &&
           hypotf(body_motion.target_forward,body_motion.target_right)>0);
    /* The encoder pose is inside 4 cm; a new sighting moves it 2 cm further out. */
    if (with_vision) {
        fd_dock_center_sample(3.5f,0,9);
        fd_item(&vision.upper,0,zone.kind,zone.zx-2.0f,zone.zy,0);
        move();
        assert(step==fd_public_stage(FD_ALIGN) && hui_ku_stage()==HUI_VISUAL && goal_x()<-5);
    }
    fd_dock_center_sample(3.5f,0,9);
    here=fd_car();
    if (with_vision) {
        vision.upper.objects[0].angle+=6.0f;
        bearing=vision.upper.objects[0].angle*FD_RAD;
    } else {
        fd_camera(&vision.upper,0);
        bearing=fd_wrap(atan2f(zone.zx-here.x,zone.zy-here.y)-field_map.robot.yaw);
    }
    target_imu=angle_body+bearing;
    /* The IMU advances 3 degrees between the map sample and the handoff. */
    imu_sample(fmodf(angle_body/FD_RAD+363,360));
    move();
    assert(step==fd_public_stage(FD_INSERT) && hui_ku_stage()==HUI_COMPLETE && servo_angle==FD_EMPTY_CLAW_DEG);
    assert(!run.terminal_active && Motor_DriveEnabled());
    assert(fabsf(fd_wrap(mission.insert_imu_yaw-target_imu))<.001f);
    fd_assert_insert_wheels(fd_wrap(target_imu-angle_imu)/FD_RAD);
    fd_test_pose(here.x,here.y,target_imu/FD_RAD);
    fd_camera(&vision.upper,0); fd_lower_green();
    move();
    assert(step==fd_public_stage(FD_INSERT) && Motor_DriveEnabled());
    fd_assert_insert_wheels(0);

    /* A valid but shifted bay observation in 207 must not correct or restart the push. */
    fd_test_pose(here.x,here.y,target_imu/FD_RAD);
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,zone.kind,zone.zx-6,zone.zy,0);
    const uint32_t fixes=run.fixes;
    hui_ku_observe_upper();
    move();
    assert(step==207 && !mission.dock_active && Motor_DriveEnabled() &&
           servo_angle==FD_EMPTY_CLAW_DEG && run.fixes==fixes &&
           fd_dist(fd_car(),here)<.01f && !mission.released_count);
    key_press(key4_Pin); stopped();
    fd_wire_log(with_vision?"DOCK_WITH_VISION":"DOCK_WITHOUT_VISION");
    puts("PASS: KEY3 switches directly to pushing toward the bay bearing and holds it through upper-camera loss");
}

static void fd_wire_log(const char *label)
{
    unsigned before;
    uint32_t cursor=0;
    WireFrame decoded;
    assert(hui_log.sealed);
    hui_log.boot=12011U;
    faraway_set_reset_flags(0x06000000U);
    reset_wire(); payload.length=0; refill_budget(tick); send_info(tick); drain();
    assert(wire_find(wire,wire_size,U5_INFO,&decoded) &&
           decoded.length==34 && wire_u32(decoded.payload+30)==0x06000000U);
    wire_vector("BOOT",wire,wire_size);
    reset_wire();
    for (unsigned i=0;i<50;++i) {
        payload.length=0;refill_budget(tick);
        if (send_hui_meta(tick)) break;
        tick+=10;
    }
    drain();
    assert(wire_find(wire,wire_size,U5_KEY2_META,&decoded));
    wire_vector(label,wire,wire_size);
    while (cursor<hui_log.seq) {
        unsigned retry;
        reset_wire();
        hui_log.read_seq=cursor;
        for (retry=0;retry<200;++retry) {
            payload.length=0;refill_budget(tick);
            if (send_hui_chunk(tick)) break;
            tick+=10;
        }
        assert(retry<200); drain();
        assert(wire_find(wire,wire_size,U5_KEY2_CHUNK,&decoded));
        before=cursor;cursor=wire_u32(decoded.payload+12);
        assert(cursor>before);
        wire_vector(label,wire,wire_size);
    }
}

static void fd_startup_sequence(void)
{
    FdPoint p;
    fd_start_fixture();
    fd_test_pose(FIELD_START_X_CM,FIELD_START_Y_CM,0);
    move();
    assert(step==116 && body_motion.target_forward>0 && body_motion.target_right<0 &&
           body_motion.target_turn==0 && !mission.origin);

    tick+=10000U;
    fd_test_pose(147,150,0);
    move();
    assert(step==116 && body_motion.target_right>0 && body_motion.target_turn==0);
    fd_test_pose(150,150,0);
    move(); stopped();
    assert(step==117);
    move();
    assert(body_motion.target_forward==0 && body_motion.target_right==0 && body_motion.target_turn==180);

    fd_test_pose(150,150,179);
    move(); assert(step==117 && body_motion.target_turn==180);
    tick+=3000U;
    fd_test_pose(150,150,359.9f);
    move(); assert(step==117 && body_motion.target_turn==180);
    fd_test_pose(150,150,360.1f);
    move(); stopped();
    assert(step==118);
    move();
    assert(body_motion.target_forward==-FD_RETREAT_SPEED_CM_S &&
           body_motion.target_right==0 && body_motion.target_turn==0);

    tick+=3000U;
    p=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-19.9f);
    fd_test_pose(p.x,p.y,360.1f);
    move(); assert(step==118 && body_motion.target_forward<0);
    p=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-20.1f);
    fd_test_pose(p.x,p.y,360.1f);
    fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==100 && mission.trip==1 && mission.target_kind==VISION_GREEN &&
           !mission.origin && !mission.released_count);

    move(); assert(step==100); stopped();
    for (unsigned i=0;i<2;++i) {
        fd_test_pose(p.x,p.y,360.1f);
        fd_lower_green();
        move(); stopped();
        assert(step==100 && !mission.grip_pending);
    }
    fd_camera(&vision.lower,0);
    move(); assert(step==201); stopped();
    key_press(key4_Pin);
    fd_wire_log("STARTUP");
    puts("PASS: KEY3 centre travel, 360-degree spin and 20 cm reverse continue past former time limits before first green");
}

static void fd_opening_pile_frame(float shift)
{
    fd_camera(&vision.upper,5);
    fd_item(&vision.upper,0,VISION_GREEN,124+shift,170,0);
    fd_item(&vision.upper,1,VISION_ORANGE,132+shift,166,0);
    fd_item(&vision.upper,2,VISION_BLACK,136+shift,175,0);
    fd_item(&vision.upper,3,VISION_GREEN,175,178,0);
    fd_item(&vision.upper,4,VISION_GREEN,131,169,0);
    vision.upper.objects[4].in_safety_zone=1;
}

static void fd_startup_locks_pile(void)
{
    const FdPoint center={150,150},pile={(124+132+136)/3.0f+1,511/3.0f};
    const float yaw=-55;

    fd_start_fixture();
    fd_test_pose(208,118,0);
    move();
    assert(step==116 && fd_dist(mission.plan.goal,center)<.01f && body_motion.target_turn<0);

    fd_test_pose(192,123,yaw);
    fd_opening_pile_frame(0);
    move();
    assert(mission.startup.seen && !mission.startup.locked && fd_dist(mission.plan.goal,center)<.01f);
    move();
    assert(!mission.startup.locked);

    fd_test_pose(191,124,yaw);
    fd_camera(&vision.upper,0);
    move();
    assert(!mission.startup.seen && !mission.startup.locked);
    fd_test_pose(190,125,yaw);
    fd_opening_pile_frame(0);
    move();
    assert(!mission.startup.locked);

    tick+=250U;
    fd_test_pose(180,132,yaw);
    fd_opening_pile_frame(1);
    move();
    assert(step==116 && mission.reason==FD_START_PILE_LOCKED && mission.startup.locked);
    assert(fd_dist(mission.plan.goal,pile)<.12f);
    assert(fabsf(hypotf(body_motion.target_forward,body_motion.target_right)-TASK_DEFAULT_SPEED_CM_S)<.01f &&
           body_motion.target_turn==0);

    fd_test_pose(center.x,center.y,yaw);
    fd_camera(&vision.upper,0);
    move();
    assert(step==116 && fd_dist(mission.plan.goal,pile)<.12f && body_motion.target_turn==0);
    fd_test_pose(pile.x-3,pile.y,yaw);
    fd_opening_pile_frame(16);
    move();
    assert(step==116 && fd_dist(mission.plan.goal,pile)<.12f);
    fd_test_pose(pile.x,pile.y,yaw);
    move(); stopped();
    assert(step==117 && mission.reason==FD_START_AT_PILE);
    move();
    assert(body_motion.target_forward==0 && body_motion.target_right==0 && body_motion.target_turn==180);
    key_press(key4_Pin);
    fd_wire_log("STARTUP_PILE");
    puts("PASS: KEY3 confirms the clustered blocks in two fresh frames, then follows the locked pile centre");
}

static void fd_startup_blue_restarts(void)
{
    int direction;
    fd_start_fixture();
    fd_test_pose(150,150,0);
    move(); assert(step==117);
    mission.startup.seen=mission.startup.locked=1;
    fd_test_pose(150,150,90);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_BLUE;
    move();
    assert(step==112 && mission.encounter.blue_swing_resume==FD_START_CENTER &&
           !mission.startup.seen && !mission.startup.locked);
    direction=mission.encounter.direction;
    fd_test_pose(150,150,90+direction*135);
    move(); assert(mission.reason==FD_SWING_BACK);
    fd_test_pose(150,150,90);
    move(); stopped();
    fd_test_pose(150,150,90);
    move(); assert(mission.reason==FD_CLEAR_SWING_VERIFY);
    fd_test_pose(150,150,90);
    fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==116 && mission.trip==1);
    move(); assert(step==117);
    fd_test_pose(150,150,360);
    move(); assert(step==117 && body_motion.target_turn==180);
    key_press(key4_Pin);
    assert(step==0 && !mission.owns && mission.outcome==FD_INTERRUPTED);
    stopped();
    puts("PASS: blue clearing during startup returns to the centre approach and starts a fresh turn");
}

static void fd_abandon_rechecks_orange_in_roi(void)
{
    fd_fixture();
    mission.trip=2;
    mission.stage=FD_ABANDON;
    step=205;
    mission.target_kind=VISION_ORANGE;
    fd_choose_zone(VISION_ORANGE);
    fd_camera(&vision.upper,0);
    fd_lower_green();
    vision.lower.objects[0].kind=VISION_ORANGE;
    vision.lower.objects[0].in_safety_zone=1;
    move(); stopped();
    assert(step==204 && mission.grip_pending && !mission.loaded && servo_angle==FD_LOADED_CLAW_DEG);
    fd_finish_grip_wait();
    assert(step==206 && task_info.held_kind==VISION_ORANGE);
    key_press(key4_Pin);
    fd_wire_log("ROI_205");
    puts("PASS: 205 detects orange in ROI without an upper target, closes and rechecks before 206");
}

static void fd_trial_bay_green(void)
{
    vision.upper.count=3;
    fd_item(&vision.upper,2,VISION_GREEN,gx(),gy()-37*outward(),0);
    vision.upper.objects[2].in_safety_zone=1;
}

static void fd_assert_insert_wheels(float correction)
{
    const float speed=30.0f;
    motor_process();
    assert(!motor_pwm_mode && !body_motion.active);
    assert(motor_en_pins==(motor1_En_Pin|motor2_En_Pin|motor3_En_Pin|motor4_En_Pin));
    assert(fabsf(pid_motor1.target/WHEEL_SPEED_FACTOR-(speed-correction))<.01f &&
           fabsf(pid_motor2.target/WHEEL_SPEED_FACTOR-(speed+correction))<.01f &&
           fabsf(pid_motor3.target/WHEEL_SPEED_FACTOR-(speed+correction))<.01f &&
           fabsf(pid_motor4.target/WHEEL_SPEED_FACTOR-(speed-correction))<.01f);
}

static void fd_retreat_clearance(float x,float y,float yaw)
{
    fd_test_pose(x,y,yaw); move();
    assert(mission.stage==FD_RETREAT && body_motion.target_forward==-50 &&
           servo_angle==FD_EMPTY_CLAW_DEG);
    fd_test_pose(x,y+10.1f*outward(),yaw); move();
    assert(mission.stage==FD_RETREAT && body_motion.target_forward==-50 &&
           servo_angle==FD_EMPTY_CLAW_DEG);
}

static void fd_trial_insert(void)
{
    const float approach_cm[]={30,20,15,12,10,8,5};
    const float approach_speed[]={75,55,30,30,30,30,30};
    unsigned i;
    const float raw_end=gy()-FD_TEST_INSERT_TRAVEL_CM*outward();
    const float map_end=gy()-FD_INSERT_MAP_CM*outward();
    float raw_travel;
    fd_regular_load();
    /* Let the 250 ms path telemetry interval elapse in 206. */
    for (i=0;i<sizeof(approach_cm)/sizeof(approach_cm[0]);++i) {
        fd_dock_camera(gy()+approach_cm[i]*outward(),dock_yaw(),0); move();
        assert(step==fd_public_stage(FD_ALIGN));
        assert(fabsf(hypotf(body_motion.target_forward,body_motion.target_right)-approach_speed[i])<.01f);
    }
    fd_dock_camera(gy(),dock_yaw(),0); fd_trial_bay_green(); move();
    assert(step==fd_public_stage(FD_INSERT) && mission.reason==FD_INSERT_OPEN_PUSH && servo_angle==FD_EMPTY_CLAW_DEG);
    fd_assert_insert_wheels(0);
    fd_dock_camera(gy()-10*outward(),dock_yaw(),0);
    move();
    fd_assert_insert_wheels(0);
    fd_dock_camera(raw_end+.1f*outward(),dock_yaw(),0); fd_trial_bay_green(); move();
    fd_assert_insert_wheels(0);
    assert(servo_angle==FD_EMPTY_CLAW_DEG);
    for (i=0;i<7 && mission.sent_plan.stage!=FD_INSERT;++i) {
        fd_dock_camera(raw_end+.1f*outward(),dock_yaw(),0); move();
    }
    assert(mission.sent_plan.stage==fd_public_stage(FD_INSERT));
    fd_dock_camera(raw_end,dock_yaw(),0);
    raw_travel=field_map_travel_cm();
    vision.lower.objects[0].kind=VISION_ORANGE;
    move(); fd_assert_insert_wheels(0);
    fake_attitude.pitch=7.0f;
    imu_sample(dock_yaw()); move(); fd_assert_insert_wheels(0);
    fake_attitude.pitch=-3.09f;
    imu_sample(dock_yaw()); move(); fd_assert_insert_wheels(0);
    fake_attitude.pitch=-4.0f;
    imu_sample(dock_yaw()); move(); fd_assert_insert_wheels(0);
    fake_attitude.pitch=-4.01f;
    imu_sample(dock_yaw()); move();
    fake_attitude.pitch=0.0f;
    assert(step==fd_public_stage(FD_RETREAT) && mission.release_state==1 && servo_angle==50);
    assert(Motor_DriveEnabled() && body_motion.target_forward==-50);
    assert(field_map_travel_cm()==raw_travel);
    assert(fabsf(fd_car().y-map_end)<.01f && fabsf(mission.retreat_origin.y-map_end)<.01f);
    assert(!mission.loaded && task_info.held_kind==VISION_NONE && mission.released_count==1);
    vision.connected=0;
    field_material_map.points[0]=(FieldMaterial){gx(),gy()-28*outward(),VISION_BLUE,0,0};
    field_material_map.count=1;
    fd_retreat_clearance(gx(),map_end,dock_yaw()+12);
    assert(step==fd_public_stage(FD_RETREAT) && Motor_DriveEnabled() && body_motion.target_forward==-50 &&
           body_motion.target_right==0 && body_motion.target_turn==0);
    for (i=0;i<7 && mission.sent_plan.stage!=FD_RETREAT;++i) {
        fd_test_pose(gx(),map_end+10.1f*outward(),dock_yaw()+12);
        move();
        assert(step==fd_public_stage(FD_RETREAT) && servo_angle==FD_EMPTY_CLAW_DEG && body_motion.target_forward==-50);
    }
    assert(mission.sent_plan.stage==fd_public_stage(FD_RETREAT));
    fd_test_pose(gx(),map_end+14.9f*outward(),dock_yaw()+12); move();
    assert(step==fd_public_stage(FD_RETREAT) && body_motion.target_forward==-50);
    key_press(key4_Pin);
    assert(mission.outcome==FD_INTERRUPTED);
    stopped();
    fd_wire_log("FIRST");
    puts("PASS: final approach slows from 75 to 30 cm/s; Pitch -3.09 and -4 keep pushing; -4.01 starts the 15 cm retreat");
}
static void fd_trial_at_logged_pose(void)
{
    const FdPoint origin={gx()+1.4673f,gy()-.61694f*outward()};
    const float yaw=dock_yaw()+.89989f;
    FdPoint next,mid,block;
    fd_dock_arrival();
    fake_attitude.pitch=-7.0f;
    fd_test_pose(origin.x,origin.y,yaw);
    fd_camera(&vision.upper,0); fd_lower_green();
    next=fd_at(origin,yaw*FD_RAD,0,FD_TEST_INSERT_TRAVEL_CM);
    assert(!fd_leg(origin,next,1,yaw*FD_RAD,0,NULL));
    move();
    assert(step==fd_public_stage(FD_INSERT) && servo_angle==FD_EMPTY_CLAW_DEG);
    fd_assert_insert_wheels(0);
    move();
    assert(mission.reason==FD_INSERT_OPEN_PUSH && servo_angle==FD_EMPTY_CLAW_DEG);
    fd_assert_insert_wheels(0);
    fake_attitude.pitch=0.0f;
    mid=fd_at(origin,yaw*FD_RAD,.56409f,10.78937f);
    fd_test_pose(mid.x,mid.y,yaw+2.03992f);
    fd_camera(&vision.upper,0); fd_lower_green();
    move();
    assert(servo_angle==FD_EMPTY_CLAW_DEG && fabsf(fd_wrap(field_map.robot.yaw-mission.insert_yaw))>2*FD_RAD);
    fd_assert_insert_wheels(-2.03992f);

    fd_test_pose(mid.x,mid.y,yaw-6);
    fd_camera(&vision.upper,0); fd_lower_green();
    move();
    fd_assert_insert_wheels(6);

    fd_test_pose(mid.x,mid.y,yaw+7.45990f);
    block=fd_at(mid,field_map.robot.yaw,0,8);
    fd_camera(&vision.upper,1); fd_lower_green();
    fd_item(&vision.upper,0,VISION_ORANGE,block.x,block.y,0);
    move(); fd_assert_insert_wheels(-7.45990f);
    assert(servo_angle==FD_EMPTY_CLAW_DEG);
    next=fd_at(origin,yaw*FD_RAD,0,FD_TEST_INSERT_TRAVEL_CM+.05f);
    fd_test_pose(next.x,next.y,yaw);
    fd_camera(&vision.upper,0); fd_lower_green();
    vision.lower.age_ms=FD_LOWER_AGE_MS+1U;
    fake_attitude.pitch=-7.0f;
    imu_sample(fmodf(yaw+360,360)); move();
    fake_attitude.pitch=0.0f;
    assert(step==fd_public_stage(FD_RETREAT) && mission.reason==FD_INSERT_PITCH_REACHED && servo_angle==50);
    assert(fd_dist(fd_car(),fd_at(origin,yaw*FD_RAD,0,FD_INSERT_MAP_CM))<.01f);
    puts("PASS: 207 corrects both yaw directions and releases even when the lower frame is stale at the endpoint");
}

static void fd_weighted_insert_exit(uint8_t timeout)
{
    fd_dock_arrival();
    mission.trip=2;
    mission.released_count=1;
    fake_attitude.pitch=-4.01f;
    imu_sample(dock_yaw());
    fd_dock_camera(gy(),dock_yaw(),0);
    move();
    assert(step==207);
    const uint32_t started=mission.entered;
    const FdPoint origin=mission.insert_origin;
    const float yaw=mission.insert_yaw;

    /* A low pitch from the frame at entry cannot trigger release. */
    move();
    assert(step==207 && mission.loaded && mission.released_count==1);
    fd_assert_insert_wheels(0);

    if (timeout) {
        const FdPoint short_push=fd_at(origin,yaw,0,7.9f);
        fake_attitude.pitch=-4.0f;
        tick=started+2499U-40U;
        fd_test_pose(short_push.x,short_push.y,dock_yaw());
        move();
        assert(step==207 && mission.entered==started);
        fd_assert_insert_wheels(0);
        const float raw_travel=field_map_travel_cm();
        ++tick;
        move();
        assert(step==208 && mission.reason==FD_INSERT_TIMEOUT);
        assert(field_map_travel_cm()==raw_travel);
    } else {
        fake_attitude.pitch=-4.0f;
        imu_sample(dock_yaw());
        move();
        assert(step==207);
        fake_attitude.pitch=-4.01f;
        imu_sample(dock_yaw());
        assert(fd_dist(fd_car(),origin)<.01f);
        move();
        assert(step==208 && mission.reason==FD_INSERT_PITCH_REACHED);
    }
    fake_attitude.pitch=0.0f;
    const FdPoint released=fd_at(origin,yaw,0,FD_INSERT_MAP_CM);
    assert(fd_dist(fd_car(),released)<.01f && fd_dist(mission.retreat_origin,released)<.01f);
    assert(mission.release_state && mission.released_count==2 && !mission.loaded);
    assert(Motor_DriveEnabled() && body_motion.target_forward==-50 && servo_angle==FD_EMPTY_CLAW_DEG);
    key_press(key4_Pin);
    if (timeout) fd_wire_log("INSERT_TIMEOUT");
    puts(timeout?"PASS: 207 timeout at 2500 ms applies the nominal 30 cm before retreat":
                 "PASS: 207 accepts a fresh pitch below -4 degrees before any forward travel");
}

static void fd_mixed_lower_view(void)
{
    unsigned i,j;
    const uint8_t object_count=12; /* Keep the original single-record fixture. */
    fd_fixture();
    mission.trip=2;
    mission.stage=FD_CHASE; step=203;
    mission.target_kind=VISION_ORANGE;
    fd_choose_zone(VISION_ORANGE);
    for (i=0;i<3;++i) {
        fd_test_pose(gx(),150,0);
        fd_camera(&vision.upper,0);
        fd_camera(&vision.lower,object_count);
        vision.lower.objects[0].kind=VISION_GREEN;
        vision.lower.objects[0].in_roi=1;
        vision.lower.objects[0].position_present=1;
        vision.lower.objects[0].x_mm=-30;
        vision.lower.objects[0].y_mm=70;
        vision.lower.objects[1].kind=VISION_ORANGE;
        for (j=2;j<object_count;++j) vision.lower.objects[j].kind=VISION_BLACK;
        if (!i) { move(); stopped(); assert(mission.reason==FD_BLOCK_VERIFY); }
        else first_delivery_observe_lower();
    }
    mission.now=tick;
    fd_log_lower();
    key_press(key4_Pin);
    fd_wire_log("LOWER_DIAG_TEST");
    puts("PASS: green in the ROI blocks orange pursuit; logs the three lower frames and all twelve detections per frame");
}

static FdPoint fd_start_orange_chase(void)
{
    const FdPoint orange={150,150+48*outward()};
    const float yaw=yard_yaw();
    fd_fixture();
    mission.trip=2;
    mission.target_kind=VISION_ORANGE;
    fd_choose_zone(VISION_ORANGE);
    fd_test_pose(150,150,yaw);
    /* These 111 cases have no field observation identifying the unexpected green. */
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
    fd_camera(&vision.lower,0);
    fd_begin_chase((FdTarget){orange,&vision.upper.objects[0],48,0});
    move();
    assert(step==203 && mission.origin==2 && body_motion.target_forward>0);
    vision.upper.fresh=0; /* Baseline 111 remains available without a current upper view. */
    return orange;
}

static void fd_lost_target_moves_forward(uint8_t result,uint8_t locked)
{
    const float yaw=yard_yaw();
    const float dir=outward();
    const VisionKind kind=VISION_ORANGE;
    const uint8_t chase=203;
    fd_start_orange_chase();
    fd_test_pose(150,150+26*dir,yaw);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,kind,150,150+(locked?48:60)*dir,0);
    fd_camera(&vision.lower,0);
    move();
    assert(step==chase && mission.pickup_locked==locked && mission.chase_forward &&
           body_motion.target_forward==50);

    fd_test_pose(150,150+27*dir,yaw);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_BLUE,150,150+40*dir,0);
    fd_camera(&vision.lower,1);
    vision.lower.objects[0].kind=kind; /* Visible below, still outside in_roi. */
    move();
    assert(step==chase && mission.reason==FD_ADVANCE_FORWARD && body_motion.target_forward==50);
    assert(fabsf(mission.plan.next.y-(150+62*dir))<.01f && body_motion.target_turn==0);

    fd_test_pose(150,150+33*dir,yaw);
    if (result==1) {
        fd_lower_green();
        move(); stopped();
        assert(step==204 && mission.reason==FD_GRIP_CLOSING && mission.grip_pending &&
               servo_angle==FD_LOADED_CLAW_DEG && mission.target_kind==VISION_GREEN &&
               mission.zone_kind==hui_ku_zone(0).kind);
    } else if (result==2) {
        fd_lower_green();
        vision.lower.count=2;
        vision.lower.objects[1]=(VisionObject){.kind=VISION_ORANGE,.in_roi=1};
        move();
        assert(step==111 && mission.reason==FD_ADVANCE_WRONG_CARGO && servo_angle==FD_EMPTY_CLAW_DEG &&
               body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
        fd_test_pose(150,150+18.1f*dir,yaw); move();
        assert(step==111 && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
        fd_test_pose(150,150+18*dir,yaw); move(); stopped();
        assert(step==201 && mission.stage==FD_ADVANCE_RESELECT && mission.reason==FD_ADVANCE_WRONG_CARGO);
    } else {
        fd_test_pose(150,150+61.9f*dir,yaw);
        fd_camera(&vision.lower,0);
        move();
        assert(step==chase && body_motion.target_forward==50);
        fd_test_pose(150,150+62*dir,yaw); move(); stopped();
        assert(step==201 && mission.stage==FD_ADVANCE_RESELECT && mission.reason==FD_ADVANCE_NO_CARGO);
        fd_test_pose(150,150+62*dir,yaw);
        fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,175,150+105*dir,0);
        move();
        assert(mission.trip==2 && mission.stage==FD_APPROACH && mission.target_kind==VISION_GREEN);
    }
    key_press(key4_Pin); stopped();
    fd_wire_log(!locked?"ADVANCE_UNLOCKED":result==1?"ADVANCE_CARGO":result==2?"ADVANCE_WRONG":"ADVANCE_EMPTY");
    printf("PASS: loss during forward chase advances at 50 cm/s (locked=%u, claw result=%u)\n",
           (unsigned)locked,(unsigned)result);
}

static void fd_weighted_chase_mouth(uint8_t wrong)
{
    const FdPoint goal=fd_start_orange_chase();
    const float dir=outward(),yaw=yard_yaw();
    fd_test_pose(150,150,yaw);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
    fd_lower_green();
    if (wrong) {
        vision.lower.count=2;
        vision.lower.objects[1]=(VisionObject){.kind=VISION_ORANGE,.in_roi=1};
    }
    move();
    if (wrong) {
        assert(step==111 && mission.reason==FD_ADVANCE_WRONG_CARGO &&
               body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
        fd_test_pose(150,150-15*dir,yaw); move(); stopped();
        assert(step==201 && mission.reason==FD_ADVANCE_WRONG_CARGO);
    } else {
        assert(step==204 && mission.grip_pending && mission.target_kind==VISION_GREEN &&
               mission.zone_kind==hui_ku_zone(0).kind && servo_angle==FD_LOADED_CLAW_DEG);
    }
    key_press(key4_Pin); stopped();
}

static void fd_wrong_mouth_pose(float distance_cm)
{
    fd_test_pose(150,150-distance_cm*outward(),yard_yaw());
}

static void fd_crowded_vision(void)
{
    const FdPoint target=fd_start_orange_chase();
    unsigned i,j;
    fd_test_pose(150,150,yard_yaw());
    fd_camera(&vision.upper,VISION_MAX_OBJECTS);
    for (i=0;i<VISION_MAX_OBJECTS-1U;++i)
        vision.upper.objects[i].kind=VISION_BLUE_CASUALTY_ZONE;
    fd_item(&vision.upper,VISION_MAX_OBJECTS-1U,VISION_ORANGE,target.x,target.y,0);
    fd_camera(&vision.lower,0);
    move();
    assert(step==203 && mission.upper_ready && body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    for (i=0;i<FD_VOTES;++i) {
        fd_test_pose(150,150,yard_yaw());
        fd_camera(&vision.lower,VISION_MAX_OBJECTS);
        for (j=0;j<VISION_MAX_OBJECTS;++j) vision.lower.objects[j].kind=VISION_GREEN;
        first_delivery_observe_lower();
    }
    assert(mission.lower_count==FD_VOTES && task_info.outside_frames==FD_VOTES);
    mission.now=tick;
    fd_log_lower();
    key_press(key4_Pin);
    fd_wire_log("DENSE_LOWER");
    puts("PASS: KEY3 chases upper target 24 and exports all three 24-object lower frames");
}

static void fd_wrong_mouth_mark_stopped(float distance_cm)
{
    fd_wrong_mouth_pose(distance_cm);
    move(); stopped();
    assert(step==111 && mission.recovery==FD_RECOVERY_RECHECK);
}

static void fd_wrong_mouth_reverses_30(void)
{
    fd_start_orange_chase();
    unsigned i;
    uint32_t stop_frame;
    float stop_y;
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    vision.lower.count=2;
    vision.lower.objects[1].kind=VISION_GREEN;
    vision.lower.objects[1].in_roi=1;
    move();
    assert(step==111 && mission.mouth_reverse.cause==FD_MOUTH_MULTIPLE &&
           mission.recovery==FD_RECOVERY_BACK && mission.mouth_reverse.segment==1);
    assert(servo_angle==FD_EMPTY_CLAW_DEG && mission.mouth_phase==FD_MOUTH_IDLE &&
           body_motion.target_forward==-50 && body_motion.target_right==0 && body_motion.target_turn==0);
    for (i=1;i<=2;++i) {
        fd_wrong_mouth_pose(5.0f*i);
        fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
        if (i==1) {
            const FdPoint behind=fd_at(fd_car(),field_map.robot.yaw,0,-8);
            fd_map_blue(behind);
            fd_camera(&vision.upper,1);
            fd_item(&vision.upper,0,VISION_GREEN,behind.x,behind.y,0);
        }
        move();
        assert(step==111 && mission.mouth_reverse.segment==1 &&
               fabsf(mission.retreat_origin.y-150)<.01f && body_motion.target_forward==-50);
    }
    fd_wrong_mouth_pose(15);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_SETTLE && mission.reason==FD_CLEAR_MOUTH_WAIT);
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_SETTLE); /* Still the same encoder sample. */
    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    encoder2.speed=9000;
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_SETTLE && mission.mouth_reverse.segment==1);
    encoder2.speed=0;
    fd_wrong_mouth_mark_stopped(15);
    stop_frame=vision.lower.frame_id;
    stop_y=fd_car().y;

    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    vision.lower.age_ms=tick-mission.recheck_since+1U;
    move(); stopped();
    assert(step==111 && mission.mouth_reverse.segment==1);
    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    vision.lower.frame_id=stop_frame;
    move(); stopped();
    assert(step==111 && mission.recovery==FD_RECOVERY_RECHECK);

    fd_wrong_mouth_pose(15);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    vision.lower.count=2;
    vision.lower.objects[1]=(VisionObject){.kind=VISION_GREEN,.in_roi=1};
    move();
    assert(step==111 && mission.mouth_reverse.segment==2 && mission.recovery==FD_RECOVERY_BACK &&
           fabsf(mission.retreat_origin.y-stop_y)<.01f && body_motion.target_forward==-50);
    fd_wrong_mouth_pose(29.9f);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward==-50);
    fd_wrong_mouth_pose(30);
    fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==111 && mission.recovery==FD_RECOVERY_SETTLE);
    fd_wrong_mouth_mark_stopped(30);

    fd_wrong_mouth_pose(30);
    fd_camera(&vision.lower,0);
    move();
    assert(step==203 && mission.reason==FD_CLEAR_MOUTH_DONE && !Motor_DriveEnabled() && servo_angle==FD_EMPTY_CLAW_DEG);
    key_press(key4_Pin); stopped();
    fd_wire_log("MOUTH_REVERSE_30");
    puts("PASS: 111 clears an orange and green mouth despite rear blocks, checks new frames and repeats the 15 cm leg");
}

static void fd_wrong_mouth_clears_in_15(void)
{
    const FdPoint target=fd_start_orange_chase();
    /* Keep the committed target while passing through the 201 empty-mouth gate. */
    fd_state(FD_SELECT,FD_MOUTH_RESELECT);
    fd_lower_green();
    vision.lower.count=2;
    vision.lower.objects[1].kind=VISION_ORANGE;
    vision.lower.objects[1].in_roi=1;
    move();
    assert(step==111 && mission.mouth_reverse.cause==FD_MOUTH_MULTIPLE &&
           mission.mouth_reverse.segment==1 && body_motion.target_forward==-50);
    fd_wrong_mouth_pose(15);
    fd_lower_green();
    move(); stopped();
    fd_wrong_mouth_mark_stopped(15);
    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==203 && mission.reason==FD_CLEAR_MOUTH_DONE &&
           mission.mouth_reverse.segment==1 && fd_dist(mission.selected,target)<.15f);
    puts("PASS: wrong-mouth recovery precedes the 201 empty-mouth gate and exits on the first clear leg");
}

static void fd_wrong_mouth_waits_for_lower(void)
{
    fd_start_orange_chase();
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    fd_lower_green();
    vision.lower.count=2;
    vision.lower.objects[1].kind=VISION_ORANGE;
    vision.lower.objects[1].in_roi=1; move();
    fd_wrong_mouth_pose(15); fd_lower_green(); move(); stopped();
    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    vision.lower.age_ms=FD_LOWER_AGE_MS+1U;
    move(); stopped();
    assert(step==111 && mission.recovery==FD_RECOVERY_RECHECK && !mission.lower_ready);
    vision.lower.available=0;
    tick+=FD_WAIT+1U;
    fd_wrong_mouth_pose(15); move(); stopped();
    assert(step==111 && mission.reason==FD_CLEAR_MOUTH_WAIT && mission.mouth_reverse.segment==1 &&
           mission.outcome==FD_RUNNING && !mission.lower_ready);
    fd_wrong_mouth_pose(15);
    fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==203 && mission.reason==FD_CLEAR_MOUTH_DONE);
    puts("PASS: expired or absent lower frames keep 111 stopped until a fresh empty frame");
}

static void fd_lower_cargo(const VisionKind *kinds,unsigned count);

static void fd_wrong_mouth_key4(void)
{
    fd_start_orange_chase();
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    const VisionKind wrong[]={VISION_ORANGE,VISION_GREEN};
    fd_lower_cargo(wrong,2); move();
    fd_wrong_mouth_pose(5);
    fd_lower_cargo(wrong,2);
    move();
    assert(step==111 && body_motion.target_forward<0 && mission.recovery==FD_RECOVERY_BACK);
    for (unsigned i=0;i<3;++i) {
        fd_wrong_mouth_pose(5);
        fd_camera(&vision.lower,0);
        move();
    }
    assert(step==111 && body_motion.target_forward==-50 && mission.mouth_reverse.segment==1 &&
           fabsf(fd_reverse_distance(fd_car())-5)<.01f);
    key_press(key4_Pin);
    assert(step==0 && !first_delivery_controls() && mission.outcome==FD_INTERRUPTED && hui_log.sealed);
    stopped();
    fd_wrong_mouth_pose(5); fd_lower_green(); move(); stopped();
    fd_wire_log("MOUTH_REVERSE_KEY4");
    puts("PASS: nonblue clearing keeps the same leg; KEY4 interrupts at 5 cm");
}

static void fd_orange_mouth_frame(unsigned count)
{
    fd_camera(&vision.lower,(uint8_t)count);
    for (unsigned i=0;i<count;++i) {
        vision.lower.objects[i].kind=VISION_ORANGE;
        vision.lower.objects[i].in_roi=1;
    }
}

static void fd_orange_only_grip(unsigned count)
{
    fd_start_orange_chase();
    fd_orange_mouth_frame(count);
    move(); stopped();
    assert(step==204 && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_wait_for_grip_recheck();
    ++tick;
    fd_orange_mouth_frame(count);
    if (count<VISION_MAX_OBJECTS) {
        vision.lower.objects[vision.lower.count++].kind=VISION_GREEN; /* Outside the mouth. */
    }
    move();
    assert(step==206 && mission.loaded && mission.zone_kind==hui_ku_zone(1).kind &&
           mission.held_kinds==(1U<<VISION_ORANGE) && servo_angle==FD_LOADED_CLAW_DEG);
    key_press(key4_Pin); stopped();
    printf("PASS: %u orange detections in the mouth qualify before the reverse ends\n",count);
}

static void fd_multiple_mouth_keeps_retreating(void)
{
    const float backed=FD_GRIP_BACK_CM+.05f;
    fd_start_orange_chase();
    fd_state(FD_LOAD,FD_VERIFY_LOAD);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move(); stopped();
    assert(mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_orange_mouth_frame(2);
    move(); stopped();
    assert(step==204 && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_wait_for_grip_recheck();
    fd_wrong_mouth_pose(backed);
    fd_orange_mouth_frame(1);
    first_delivery_observe_lower();
    assert(task_info.inside_frames==1);
    fd_wrong_mouth_pose(backed);
    fd_orange_mouth_frame(2);
    vision.lower.objects[1].kind=VISION_GREEN;
    move(); stopped();
    assert(step==111 && mission.mouth_reverse.cause==FD_MOUTH_MULTIPLE &&
           mission.recovery==FD_RECOVERY_OPEN && !mission.grip_pending &&
           servo_angle==FD_EMPTY_CLAW_DEG);
    tick=mission.mouth_reverse.opened_at+FD_GRIP_WAIT_MS-41U;
    fd_wrong_mouth_pose(backed); move(); stopped();
    ++tick; move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward==-50);
    fd_wrong_mouth_pose(backed+15.05f); move(); stopped();
    fd_wrong_mouth_mark_stopped(backed+15.05f);
    fd_wrong_mouth_pose(backed+15.05f);
    fd_orange_mouth_frame(2);
    vision.lower.objects[1].kind=VISION_GREEN;
    move();
    assert(step==111 && mission.mouth_reverse.segment==2 && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==-50 && !mission.grip_pending);
    fd_wrong_mouth_pose(backed+30.1f); move(); stopped();
    fd_wrong_mouth_mark_stopped(backed+30.1f);
    fd_wrong_mouth_pose(backed+30.1f); fd_camera(&vision.lower,0); move(); stopped();
    assert(step==203 && mission.reason==FD_CLEAR_MOUTH_DONE);
    puts("PASS: a new mixed-color frame vetoes an earlier orange-only vote and enters 111");
}

static void fd_orange_ambiguous_recheck(VisionKind result)
{
    const float backed=FD_GRIP_BACK_CM+.05f;
    fd_start_orange_chase();
    mission.now=tick;
    fd_state(FD_LOAD,FD_VERIFY_LOAD);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move(); stopped();
    assert(step==204 && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);

    fd_wrong_mouth_pose(0);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_BLACK;
    vision.lower.age_ms=tick-mission.grip_started+139U; /* Captured before the close. */
    move(); stopped();
    assert(step==204 && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_wait_for_grip_recheck();
    for (unsigned i=0;i<2;++i) {
        fd_wrong_mouth_pose(backed);
        fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
        vision.lower.objects[0].in_roi=0;
        move();
        if (!i) assert(mission.orange_outside_frames==1 && !task_info.outside_frames);
    }
    assert(step==111 && mission.orange_recheck && !mission.loaded &&
           servo_angle==FD_LOADED_CLAW_DEG && body_motion.target_forward==-50);
    assert(!task_info.inside_frames); /* No vote from before the extra reverse. */
    if (result==VISION_ORANGE) {
        fd_wrong_mouth_pose(backed+5);
        fd_orange_mouth_frame(2);
        move();
        assert(step==206 && mission.loaded && mission.reason==FD_ORANGE_RECHECK_OK &&
               mission.zone_kind==hui_ku_zone(1).kind && servo_angle==FD_LOADED_CLAW_DEG);
    } else {
        fd_wrong_mouth_pose(backed+9);
        fd_camera(&vision.lower,result!=VISION_NONE);
        if (result!=VISION_NONE) vision.lower.objects[0].kind=VISION_ORANGE;
        move();
        fd_wrong_mouth_pose(backed+15.1f);
        fd_camera(&vision.lower,result!=VISION_NONE);
        if (result!=VISION_NONE) vision.lower.objects[0].kind=VISION_ORANGE;
        move(); stopped();
        assert(mission.recovery==FD_RECOVERY_SETTLE && servo_angle==FD_LOADED_CLAW_DEG);
        fd_wrong_mouth_pose(backed+15.1f); move(); stopped();
        assert(step==203 && servo_angle==FD_EMPTY_CLAW_DEG &&
               mission.reason==(result==VISION_NONE?FD_ORANGE_RECHECK_EMPTY:FD_GRIP_RECHECK_FAILED));
    }
    key_press(key4_Pin);
    fd_wire_log(result==VISION_ORANGE?"ORANGE_RECHECK_OK":
                result==VISION_NONE?"ORANGE_RECHECK_EMPTY":"ORANGE_RECHECK_TIMEOUT");
    puts("PASS: ambiguous orange is rechecked while reversing and resolved by wheel stop");
}

static void fd_push_latched_load(void)
{
    unsigned i;
    uint32_t lower_frame;
    fd_dock_arrival();
    fd_dock_camera(gy(),dock_yaw(),0);
    move();
    assert(step==fd_public_stage(FD_INSERT));
    lower_frame=mission.lower_frame;
    fd_dock_camera(gy()-10*outward(),dock_yaw(),0);
    move();
    fd_assert_insert_wheels(0);

    for (i=0;i<3;++i) {
        fd_dock_camera(gy()-10*outward(),dock_yaw(),0);
        vision.lower.count=2;
        vision.lower.objects[1]=vision.lower.objects[0];
        move();
        assert(step==fd_public_stage(FD_INSERT) && mission.loaded && servo_angle==FD_EMPTY_CLAW_DEG);
        fd_assert_insert_wheels(0);
    }
    assert(mission.reason==FD_INSERT_OPEN_PUSH && !task_info.inside_frames);

    for (i=0;i<3;++i) {
        fd_dock_camera(gy()-10*outward(),dock_yaw(),0);
        fd_camera(&vision.lower,0);
        move();
        assert(step==fd_public_stage(FD_INSERT) && mission.lower_frame==lower_frame);
        fd_assert_insert_wheels(0);
    }
    vision.lower.age_ms=FD_LOWER_AGE_MS+1U;
    move();
    assert(step==fd_public_stage(FD_INSERT) && mission.loaded && mission.lower_frame==lower_frame);
    fd_assert_insert_wheels(0);
    fd_dock_camera(gy()-FD_TEST_INSERT_TRAVEL_CM*outward(),dock_yaw(),0);
    vision.lower.objects[0].kind=VISION_BLUE;
    vision.lower.objects[0].in_roi=0;
    move();
    assert(step==fd_public_stage(FD_INSERT) && servo_angle==FD_EMPTY_CLAW_DEG);
    fd_assert_insert_wheels(0);
    fake_attitude.pitch=-4.01f;
    imu_sample(dock_yaw()); move();
    fake_attitude.pitch=0.0f;
    assert(step==fd_public_stage(FD_RETREAT) && mission.reason==FD_INSERT_PITCH_REACHED && servo_angle==FD_EMPTY_CLAW_DEG);
    assert(body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    key_press(key4_Pin);
    assert(!mission.owns && mission.outcome==FD_INTERRUPTED);
    stopped();
    puts("PASS: push ignores lower-camera reports apart from blue in the claw and exits on Pitch below -4 degrees");
}

static void fd_chase_direct_and_detour(void)
{
    const FdPoint green={210,140};
    FdPoint via;
    float yaw;

    fd_fixture();
    /* Position and visual bearing at the first rejection in the field log. */
    fd_test_pose(276.59097f,130.48953f,-1.35998f);
    mission.stage=FD_CHASE; step=fd_public_stage(mission.stage);
    mission.selected=(FdPoint){271.44351f,159.27032f};
    mission.target_lock.point=mission.selected;
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,mission.selected.x,mission.selected.y,0);
    vision.upper.objects[0].angle=-11.11f;
    assert(!fd_leg(fd_car(),fd_car(),0,field_map.robot.yaw,1,NULL));
    move();
    assert(step==fd_public_stage(FD_CHASE) && mission.route==FD_DIRECT && mission.reason==FD_VISIBLE_OBJECT);
    assert(Motor_DriveEnabled() && steer_state.source==1 &&
           body_motion.target_forward==0 && body_motion.target_turn<0);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_GREEN,mission.selected.x,mission.selected.y,0);
    vision.upper.objects[0].angle=-6;
    move();
    assert(body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S &&
           body_motion.target_right==0 && servo_angle==FD_EMPTY_CLAW_DEG);

    fd_fixture();
    /* The next field run also rejected the straight-route width at this yaw. */
    fd_test_pose(284.7907f,75.2434f,-4.73f);
    mission.stage=FD_CHASE; step=fd_public_stage(mission.stage);
    mission.selected=(FdPoint){263.5523f,156.6522f};
    mission.target_lock.point=mission.selected;
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,mission.selected.x,mission.selected.y,0);
    vision.upper.objects[0].angle=-15.17f;
    assert(!fd_leg(fd_car(),mission.selected,0,field_map.robot.yaw,0,&vision.upper.objects[0]));
    move();
    assert(step==203 && mission.reason==FD_NO_TARGET);
    stopped();

    fd_fixture();
    fd_test_pose(100,140,90);
    mission.stage=FD_CHASE; step=fd_public_stage(mission.stage);
    mission.selected=green;
    mission.target_lock.point=green;
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    fd_item(&vision.upper,1,VISION_ORANGE,155,140,0);
    move();
    assert(step==fd_public_stage(FD_CHASE) && (mission.route==FD_LEFT || mission.route==FD_RIGHT));
    assert(Motor_DriveEnabled() && body_motion.target_right!=0 && body_motion.target_turn==0);
    via=mission.via;
    assert(mission.plan.kind==FD_NEXT_POINT && fd_dist(mission.plan.next,via)<.1f);

    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_ORANGE,155,140,0);
    move();
    assert(Motor_DriveEnabled() && mission.via_mode && fd_dist(mission.via,via)<.1f);

    yaw=atan2f(green.x-via.x,green.y-via.y)/FD_RAD;
    fd_test_pose(via.x,via.y,yaw);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    move();
    assert(step==fd_public_stage(FD_CHASE) && mission.route==FD_DIRECT && !mission.via_mode);
    assert(steer_state.source==1 && body_motion.target_forward==50 && body_motion.target_right==0);
    assert(mission.plan.kind==FD_NEXT_OBJECT);
    puts("PASS: pursuit follows direct camera control, rejects a narrow entry and resumes after a detour");
}

static void fd_first_green_reselects(void)
{
    const FdPoint car={150,150},original={150,210},other={168,199};
    fd_fixture();
    fd_test_pose(car.x,car.y,0);
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,original.x,original.y,0);
    fd_item(&vision.upper,1,VISION_ORANGE,188,185,0);
    field_map.frame=vision.upper.frame_id; field_map.aligned=1; field_map.count=2;
    field_map.points[0]=(FieldPoint){original.x,original.y,0,1,1};
    move(); assert(step==201);
    move(); assert(step==202 && mission.trip==1 && mission.target_lock.track==1);
    move(); assert(step==203 && !mission.pickup_locked);

    fd_test_pose(car.x,car.y,0);
    fd_camera(&vision.upper,3); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,other.x,other.y,0);
    fd_item(&vision.upper,1,VISION_BLACK,120,195,0);
    fd_item(&vision.upper,2,VISION_ORANGE,188,185,0);
    field_map.frame=vision.upper.frame_id; field_map.count=3;
    field_map.points[0]=(FieldPoint){other.x,other.y,0,2,1};
    move();
    assert(step==203 && mission.trip==1 && mission.target_kind==VISION_GREEN &&
           mission.target_lock.track==2 && !mission.partner.kind && body_motion.target_forward>0);
    assert(fd_score_from(VISION_BLACK,(FdPoint){120,195},2,car,0,0,
                         &vision.upper.objects[1],NULL).rejected==FD_REJ_KIND);
    assert(fd_score_from(VISION_ORANGE,(FdPoint){188,185},2,car,0,0,
                         &vision.upper.objects[2],NULL).rejected==FD_REJ_KIND);
    key_press(key4_Pin); stopped();
    fd_wire_log("FIRST_WEIGHTED_GREEN");
    puts("PASS: trip 1 enters 201 and 203, then follows another visible green without scanning");
}

static void fd_pile_scene(float y,float yaw,uint8_t blocked)
{
    fd_test_pose(150,y,yaw);
    fd_camera(&vision.upper,blocked?4:1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,150,215,0);
    if (blocked) {
        fd_item(&vision.upper,1,VISION_BLUE,150,175,0);
        fd_item(&vision.upper,2,VISION_GREEN,138,175,0);
        fd_item(&vision.upper,3,VISION_ORANGE,162,175,0);
    }
}

static void fd_clear_blocked_pile(uint8_t key4)
{
    fd_fixture();
    fd_pile_scene(150,0,1);
    fd_begin_chase((FdTarget){{150,215},&vision.upper.objects[0],65,0});
    mission.now=tick;
    fd_upper();
    assert(fd_try_pile_clear((FdPoint){150,175},VISION_BLUE));
    assert(step==114 && mission.reason==FD_PILE_APPROACH && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S && body_motion.target_turn==0);
    assert(fd_dist(mission.pile.point,(FdPoint){150,175})<.1f);

    fd_pile_scene(175,0,0); move();
    assert(step==114 && mission.reason==FD_PILE_TURN && body_motion.target_forward==0 &&
           body_motion.target_right==0 && body_motion.target_turn==FD_SWING_SPEED_DEG_S);
    faraway_report(); drain();
    if (key4) {
        key_press(key4_Pin); stopped();
        assert(mission.outcome==FD_INTERRUPTED);
        return;
    }

    fd_pile_scene(175,359,0); move();
    assert(step==114 && mission.reason==FD_PILE_TURN && body_motion.target_turn==FD_SWING_SPEED_DEG_S);
    fd_pile_scene(175,360,0); move(); stopped();
    assert(step==114 && mission.reason==FD_PILE_LOOK);

    fd_pile_scene(175,360,0); vision.upper.age_ms=50; move(); stopped();
    assert(step==114 && mission.reason==FD_PILE_LOOK);
    fd_pile_scene(175,360,0); move(); stopped();
    assert(step==201 && mission.reason==FD_PILE_LOOK);
    move(); assert(step==202);
    move();
    assert(step==203 && mission.reason==FD_VISIBLE_OBJECT && Motor_DriveEnabled() &&
           body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    key_press(key4_Pin); stopped();
    fd_wire_log("PILE_CLEAR");
    puts("PASS: mid-trip pile clearing turns 360 degrees and returns to 201 on a post-turn frame");
}

static void fd_retry_after_pickup_loss(uint16_t trip)
{
    const FdPoint target={180,172},pushed={180,190};
    unsigned i;
    fd_fixture();
    mission.trip=trip;
    fd_test_pose(180,150,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,target.x,target.y,0);
    fd_begin_chase((FdTarget){target,&vision.upper.objects[0],22,1});
    move();
    assert(mission.pickup_locked && body_motion.target_forward==50 && servo_angle==FD_EMPTY_CLAW_DEG);

    fd_test_pose(180,157,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    fd_start_recovery(FD_GRIP_RECHECK_EMPTY);
    move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK &&
           mission.reason==FD_PICKUP_REVERSE && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    assert(mission.plan.kind==FD_NEXT_POINT && fabsf(mission.plan.next.y-142)<.01f);

    for (i=1;i<=7;++i) {
        fd_test_pose(180,157-2.0f*i,0);
        fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
        move();
        assert(step==111 && servo_angle==FD_EMPTY_CLAW_DEG &&
               body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    }
    assert(mission.sent_plan.stage==FD_RECOVER);
    fd_test_pose(180,142.1f,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,pushed.x+32,pushed.y,0);
    move(); assert(step==111 && mission.recovery==FD_RECOVERY_BACK &&
                   body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    fd_test_pose(180,141.9f,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==203 && mission.recovery==FD_RECOVERY_FIND &&
           mission.reason==FD_PICKUP_REACQUIRE);
    if (trip>1) {
        fd_camera(&vision.upper,0); move();
        assert(step==203 && mission.reason==FD_PICKUP_REACQUIRE && servo_angle==FD_EMPTY_CLAW_DEG);
        stopped();
    }
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_GREEN,pushed.x,pushed.y,0);
    move();
    assert(step==203 && mission.recovery==FD_RECOVERY_IDLE &&
           fd_dist(mission.selected,pushed)<.1f && body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    key_press(key4_Pin);
    if (trip==1) fd_wire_log("PICKUP_RETRY");
    puts("PASS: near pickup loss reverses 15 cm, then tracks the displaced target again");
}

static void fd_retry_rejoins_during_reverse(uint16_t trip)
{
    const FdPoint goal={150,210},other={184,210};
    fd_fixture();
    mission.trip=trip;
    mission.target_kind=VISION_GREEN;
    mission.origin=2;
    mission.selected=goal;
    mission.target_lock=(FdPickupTarget){goal,0};
    fd_test_pose(150,190,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    fd_start_recovery(FD_PICKUP_REVERSE);
    move();
    assert(step==111 && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);

    fd_test_pose(150,186,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
    vision.upper.age_ms=45; /* Captured before the 111 transition. */
    move();
    assert(step==111 && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);

    fd_test_pose(150,184,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,other.x,other.y,0);
    move();
    assert(step==111 && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);

    fd_test_pose(150,182,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
    move();
    assert(fd_reverse_distance(fd_car())<FD_RECOVERY_CM);
    assert(step==203 && mission.reason==FD_VISIBLE_OBJECT &&
           Motor_DriveEnabled() && body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    assert(fd_dist(mission.selected,goal)<.1f && servo_angle==FD_EMPTY_CLAW_DEG);
    key_press(key4_Pin); stopped();
    puts("PASS: a fresh match to the original target ends empty recovery after 8 cm and chases in the same cycle");
}

static void fd_retry_recheck(uint16_t trip)
{
    fd_fixture();
    mission.trip=trip;
    mission.stage=FD_RECOVER;
    mission.selected=(FdPoint){180,100};
    fd_test_pose(180,150,170);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    fd_resume_chase(FD_PICKUP_REACQUIRE);
    move(); stopped();
    assert(step==203 && mission.reason==FD_PICKUP_REACQUIRE);

    tick=mission.entered+459U;
    fd_test_pose(180,150,170);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==203 && mission.now-mission.entered==499U);

    ++tick; move(); stopped();
    assert(step==205 && mission.recovery==FD_RECOVERY_IDLE);
    if (trip>1) {
        move(); stopped();
        assert(step==201);
    }
    key_press(key4_Pin);
    if (trip>1) fd_wire_log("PICKUP_RECHECK");
    printf("PASS: trip %u waits without moving until pickup recovery expires at 500 ms\n",(unsigned)trip);
}

static void fd_approach_turn_and_wait(void)
{
    fd_fixture();
    fd_test_pose(180,140,-45);
    mission.stage=FD_APPROACH; step=fd_public_stage(mission.stage);
    mission.selected=(FdPoint){180,220}; mission.approach=(FdPoint){180,194};
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move();
    assert(step==fd_public_stage(FD_APPROACH) && hypotf(body_motion.target_forward,body_motion.target_right)>0 &&
           body_motion.target_turn>0);

    fd_test_pose(180,145,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,202.5f,220,0);
    move();
    assert(step==fd_public_stage(FD_CHASE) && fabsf(mission.target_lock.point.x-202.5f)<.15f);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,VISION_GREEN,220,220,0);
    move();
    assert(step==203 && fabsf(mission.selected.x-220.0f)<.15f);

    fd_fixture();
    fd_test_pose(185,160,-10);
    mission.stage=FD_APPROACH; step=fd_public_stage(mission.stage);
    mission.selected=(FdPoint){185,186}; mission.approach=(FdPoint){185,160};
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move();
    assert(!mission.approach_aimed && body_motion.target_turn>0 && body_motion.target_forward==0);
    fd_test_pose(185,160,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==fd_public_stage(FD_APPROACH) && mission.approach_aimed && mission.approach_aim_at==tick);
    tick+=459; fd_test_pose(185,160,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); stopped(); assert(step==fd_public_stage(FD_APPROACH));
    ++tick; move(); assert(step==205 && mission.reason==FD_TARGET_RECHECK_MISSED);
    puts("PASS: 202 turns while moving, accepts 22.5 cm first match, waits from 499 to 500 ms only after aiming");
}

static void fd_approach_route_timeout(uint8_t recovered)
{
    const FdPoint here={161.7f,128.9f},goal={166.1f,151.4f};
    FdChoice choice={.point=goal,.kind=VISION_BLACK,.origin=2,.track=37,.route=FD_DIRECT};
    uint32_t started;
    fd_fixture();
    mission.trip=2;
    fd_test_pose(here.x,here.y,33.1f);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    fd_apply_choice(choice,FD_PICK_ROUTE);
    fd_state(FD_APPROACH,FD_ROUTE_RECHECK);
    fd_upper();
    move(); stopped();
    started=tick;
    assert(step==202 && mission.route_recheck_since==started);

    tick=started+FD_ROUTE_RECHECK_MS-41U;
    fd_test_pose(here.x,here.y,33.1f);
    fd_camera(&vision.lower,0);
    vision.upper.updated_ms=tick; /* Delivery repeats the same frame ID. */
    move(); stopped();
    assert(step==202 && mission.reason==FD_ROUTE_RECHECK && tick-started==399U);

    ++tick;
    if (recovered) fd_camera(&vision.upper,0);
    move();
    if (recovered) {
        assert(step==202 && mission.reason==FD_PICK_ROUTE && Motor_DriveEnabled() &&
               body_motion.target_forward==0 && body_motion.target_right==0 && body_motion.target_turn==-45);
        ++tick; move();
        assert(!mission.new_upper && Motor_DriveEnabled() && body_motion.target_turn==-45);
    } else {
        stopped();
        assert(step==201 && mission.reason==FD_ROUTE_RECHECK_TIMEOUT && mission.outcome==FD_RUNNING &&
               fd_route_deferred(VISION_BLACK,goal,37));
    }
    key_press(key4_Pin);
    puts(recovered?"PASS: 202 turns continuously after a clear frame at the deadline":
                   "PASS: 202 waits at 399 ms and defers the current black goal at 400 ms");
}

static void fd_blocks_and_search(void)
{
    FdPoint a,b;
    FdRoute path;
    fd_fixture();
    a=(FdPoint){100,140}; b=(FdPoint){210,140};
    fd_map_blue((FdPoint){155,185});
    assert(fd_route(a,b,0,NULL,FD_BRAKE).mode==FD_DIRECT);
    field_material_map.count=field_material_map.first_current=0;fd_map_blue((FdPoint){155,140});
    assert(fd_route(a,b,0,NULL,FD_BRAKE).mode==FD_DIRECT);
    fd_test_pose(a.x,a.y,90);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_BLUE,155,140,0);
    mission.now=tick; fd_upper();
    path=fd_route(a,b,0,NULL,FD_BRAKE);
    assert(path.mode==FD_LEFT || path.mode==FD_RIGHT);
    assert(fabsf(fd_dist(path.waypoint,(FdPoint){155,140})-12.0f)<.01f);
    move();move();
    assert(step==fd_public_stage(FD_SEARCH));
    fd_test_pose(gx(),150,0);
    fd_camera(&vision.lower,1); vision.lower.objects[0].kind=VISION_BLUE;vision.lower.objects[0].in_roi=1;
    move(); assert(step==112 && mission.encounter.blue_swing_resume && body_motion.target_forward==0);
    key_press(key4_Pin); stopped();
    puts("PASS: live blue detours, historical blue is ignored, and lower blue starts clearing on the first trip");

}

static void fd_search_ignores_blue_history(void)
{
    const FdPoint here={201.2f,123.1f},old_blue={204.9f,123.5f};

    fd_fixture();
    mission.trip=2;
    fd_test_pose(here.x,here.y,-55.8f);
    fd_map_blue(old_blue);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    fd_upper(); fd_relocate_search(fd_car());
    assert(step==210 && mission.search.moving==1 && Motor_DriveEnabled());
    assert(fd_dist(mission.search.next,here)>2 && field_material_map.count==1);
    key_press(key4_Pin); stopped();
    puts("PASS: KEY3 210 leaves the logged pose despite a historical blue point 3.7 cm from the centre");
}
static void fd_chase_lost_target_timeout(uint16_t trip)
{
    uint32_t start;
    fd_fixture();
    mission.trip=trip;
    mission.selected=(FdPoint){150,210};
    mission.target_lock=(FdPickupTarget){mission.selected,42};
    mission.origin=2;
    mission.now=tick;
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    vision.lower.age_ms=320;
    move(); stopped();
    assert(step==203 && mission.reason==FD_NO_TARGET && mission.lower_ready);
    start=mission.wait_since;

    tick=start+459U;
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    vision.lower.age_ms=400;
    move(); stopped();
    assert(tick-start==499U && step==203 && mission.lower_ready && mission.wait_since==start);
    fd_camera(&vision.lower,0);
    ++tick; move(); stopped();
    assert(tick-start==500U && step==205 && mission.reason==FD_NO_TARGET);
    assert(fd_route_deferred(VISION_GREEN,mission.selected,42));
    move(); stopped();
    assert(step==201 && mission.trip==trip);
    key_press(key4_Pin);
    printf("PASS: trip %u defers a lost target at 500 ms and returns through 205 to 201\n",(unsigned)trip);
}

static void fd_upper_wait_diagnostics(void)
{
    const FdPoint car={150,150};
    FdChoice choice=no_choice;
    uint32_t started,first_seq;
    fd_fixture();
    mission.trip=2;
    mission.now=tick;
    choice.kind=VISION_GREEN;
    choice.point=(FdPoint){170,200};
    fd_apply_choice(choice,FD_PICK_ROUTE);
    fd_test_pose(car.x,car.y,0);
    fd_camera(&vision.lower,0);
    fd_camera(&vision.upper,0);
    vision.upper.fresh=vision.upper.available=0;
    vision.upper.status=VISION_OBS_OVERFLOW;
    vision.upper.age_ms=196;
    move(); stopped();
    assert(step==202 && mission.reason==FD_UPPER_WAIT && mission.lower_ready);
    started=mission.wait_since;
    first_seq=hui_log.seq;

    ++tick;
    ++vision.upper.frame_id;
    move(); stopped();
    assert(hui_log.seq==first_seq);
    ++tick;
    ++vision.upper.frame_id;
    vision.upper.status=VISION_OBS_FAULT;
    move(); stopped();
    assert(hui_log.seq==first_seq+1U && mission.wait_since==started);

    tick=started+FD_WAIT-40U;
    fd_test_pose(car.x,car.y,0);
    fd_camera(&vision.lower,0);
    fd_camera(&vision.upper,0);
    vision.upper.fresh=vision.upper.available=0;
    vision.upper.status=VISION_OBS_FAULT;
    vision.upper.age_ms=161;
    move(); stopped();
    assert(step==202 && mission.reason==FD_UPPER_WAIT && mission.outcome==FD_PROTECTED);
    fd_wire_log("UPPER_WAIT");
    puts("PASS: changed upper status is logged during 202 wait without restarting its 3000 ms timer");
}

static void fd_old_point(void)
{
    unsigned i;
    fd_fixture();
    field_material_map.count=1;field_material_map.first_current=1;
    field_material_map.points[0]=(FieldMaterial){gx(),215,VISION_GREEN,0,0};
    move();move();
    assert(step==fd_public_stage(FD_APPROACH));
    fd_camera(&vision.upper,0);move();move();
    assert(step==fd_public_stage(FD_APPROACH) && mission.old_empty==1);
    fd_test_pose(gx(),150,0);fd_camera(&vision.upper,1);fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_ORANGE,gx(),185,0);
    move();assert(step==fd_public_stage(FD_APPROACH) && mission.old_empty==0);
    for(i=0;i<3;++i) {
        fd_test_pose(gx(),150,0);fd_camera(&vision.upper,0);fd_camera(&vision.lower,0);move();
    }
    assert(step==fd_public_stage(FD_ABANDON));
    move();assert(step==201 && mission.deferred_route_count==1);
    puts("PASS: historical points still require distinct clear frames");
}

static void fd_return_recovery(VisionKind kind,uint8_t found)
{
    unsigned i;
    float x,y=150;
    const int grip=kind==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG;
    fd_regular_load();
    if (kind!=VISION_GREEN) {
        mission.trip=2;
        mission.target_kind=kind;
        mission.held_kinds=1U<<kind;
        task_info.held_kind=kind;
        task_set_claw(grip);
        fd_choose_zone(kind);
        fd_start_home(FD_LOAD_CONFIRMED);
    }
    x=mission.goal.x;
    fd_test_pose(x,y,dock_yaw());
    fd_camera(&vision.upper,0); fd_lower_green();
    vision.lower.objects[0].kind=kind;
    move();
    fd_test_pose(x,y,dock_yaw()); fd_camera(&vision.lower,0);
    vision.lower.age_ms=tick-mission.entered; /* Exposed before the return started. */
    move();
    assert(mission.recovery==FD_RECOVERY_IDLE && task_info.inside_frames && Motor_DriveEnabled());
    vision.lower.available=vision.lower.fresh=0;
    move();
    assert(mission.recovery==FD_RECOVERY_IDLE && !mission.lower_ready && Motor_DriveEnabled());
    tick+=FD_LOWER_AGE_MS;
    for (i=0;i<2;++i) {
        fd_test_pose(x,y,dock_yaw()); fd_camera(&vision.lower,2);
        vision.lower.objects[0].kind=vision.lower.objects[1].kind=kind;
        vision.lower.objects[0].in_roi=vision.lower.objects[1].in_roi=1;
        vision.lower.age_ms=FD_LOWER_AGE_MS-60U;
        move();
        assert(mission.recovery==FD_RECOVERY_IDLE && Motor_DriveEnabled());
    }
    for (i=0;i<2;++i) {
        fd_test_pose(x,y,dock_yaw()); fd_camera(&vision.lower,0); move();
        assert(step==206 && mission.recovery==FD_RECOVERY_IDLE && Motor_DriveEnabled());
        move(); /* Re-reading the same empty exposure does not advance the window. */
        assert(step==206 && mission.recovery==FD_RECOVERY_IDLE);
    }
    assert(tick-mission.lower_samples[0].observed_ms>FD_LOWER_AGE_MS);
    assert(mission.lower_samples[0].roi_kinds&(1U<<kind));
    fd_test_pose(x,y,dock_yaw()); fd_camera(&vision.lower,0); move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK &&
           mission.reason==FD_RECOVER_REVERSE && !mission.dock_active);
    assert(task_info.outside_frames==FD_VOTES && !task_info.inside_frames && servo_angle==grip &&
           body_motion.target_forward==-50);

    fd_map_blue((FdPoint){x,y+7*outward()});
    move();
    assert(mission.recovery==FD_RECOVERY_BACK && mission.reason==FD_RECOVER_REVERSE &&
           mission.loaded && Motor_DriveEnabled() && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    field_material_map.count=field_material_map.first_current=0;
    fd_test_pose(x,y,dock_yaw()); fd_camera(&vision.lower,0); move();
    assert(body_motion.target_forward==-50);
    fd_test_pose(x,y+14.9f*outward(),dock_yaw()); fd_camera(&vision.lower,0); move();
    assert(mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward==-50);
    fd_test_pose(x,y+15*outward(),dock_yaw()); fd_camera(&vision.lower,0); move(); stopped();
    assert(step==111 && mission.recovery==FD_RECOVERY_SETTLE &&
           mission.reason==FD_RECOVER_LOOK && servo_angle==grip);
    move();
    assert(mission.recovery==FD_RECOVERY_SETTLE); /* No new encoder sample yet. */
    fd_test_pose(x,y+15*outward(),dock_yaw()); fd_lower_green();
    vision.lower.objects[0].kind=kind;
    encoder1.speed=10000;
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_SETTLE); /* The vehicle is still rolling. */
    encoder1.speed=0;
    fd_test_pose(x,y+15*outward(),dock_yaw()); fd_camera(&vision.lower,0); move(); stopped();
    assert(mission.recovery==FD_RECOVERY_RECHECK && !mission.lower_count);
    move();
    assert(!mission.lower_count); /* Duplicate frame from the settling cycle. */
    fd_test_pose(x,y+15*outward(),dock_yaw()); fd_camera(&vision.lower,0);
    vision.lower.age_ms=41; /* A distinct frame exposed before the wheels settled. */
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_RECHECK && !task_info.outside_frames && servo_angle==grip);

    if (!found) {
        fd_test_pose(x,y+15*outward(),dock_yaw());
        fd_lower_green(); /* Wrong color is still occupied, never an empty vote. */
        move(); stopped();
        assert(step==111 && mission.loaded && servo_angle==grip);
    } else {
        fd_test_pose(x,y+15*outward(),dock_yaw());
        fd_lower_green();
        vision.lower.objects[0].kind=kind;
        move();
    }
    if (found) {
        assert(step==206 && mission.recovery==FD_RECOVERY_IDLE &&
               mission.reason==FD_RECOVER_RESUME && mission.dock_active &&
               mission.loaded && task_info.held_kind==kind && servo_angle==grip &&
               hui_ku_stage()==HUI_INIT);
        move(); assert(Motor_DriveEnabled() && step==206);
    } else {
        const float dropped_y=y-FD_LOAD_NOSE*outward();
        fd_test_pose(x,y+15*outward(),dock_yaw()); fd_camera(&vision.lower,0); move();
        assert(step==203 && mission.recovery==FD_RECOVERY_DROP_FIND &&
               mission.reason==FD_RECOVER_EMPTY && !mission.loaded && !mission.dock_active &&
               task_info.held_kind==VISION_NONE && servo_angle==FD_EMPTY_CLAW_DEG);
        stopped();
        fd_test_pose(x,y+15*outward(),dock_yaw());
        fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,kind,x,dropped_y,0);
        move();
        assert(step==203 && mission.recovery==FD_RECOVERY_IDLE &&
               fabsf(mission.selected.y-dropped_y)<.1f &&
               body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S && servo_angle==FD_EMPTY_CLAW_DEG);
    }
    key_press(key4_Pin);assert(!first_delivery_controls() && step==0 && hui_log.sealed);
    if (kind==VISION_BLACK) fd_wire_log(found?"BLACK_RECOVER_FOUND":"BLACK_RECOVER_EMPTY");
    else fd_wire_log(found?"RECOVER_FOUND":"RECOVER_EMPTY");
    puts(found?"PASS: 206 backs 15 cm, waits for wheel settle and resumes on one fresh matching frame":
               "PASS: 206 backs 15 cm, waits for wheel settle and opens on one fresh empty frame");
}

static void fd_return_empty_window_boundaries(void)
{
    fd_regular_load();
    for (unsigned i=0;i<FD_VOTES;++i) {
        fd_test_pose(gx(),150,dock_yaw());
        fd_camera(&vision.upper,0);
        fd_camera(&vision.lower,0);
        if (!i) vision.lower.age_ms=tick-mission.entered;
        move();
        assert(step==206 && mission.recovery==FD_RECOVERY_IDLE && Motor_DriveEnabled());
    }
    /* Three misses alone do not make the latest occupied frame an empty mouth. */
    fd_test_pose(gx(),150,dock_yaw());
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move();
    assert(step==206 && mission.recovery==FD_RECOVERY_IDLE && Motor_DriveEnabled());

    fd_test_pose(gx(),150,dock_yaw());
    fd_camera(&vision.lower,0); move();
    assert(step==111 && mission.reason==FD_RECOVER_REVERSE && servo_angle==FD_LOADED_CLAW_DEG);
    key_press(key4_Pin);
    stopped();
    puts("PASS: 206 waits for three exposures after return started and a currently empty mouth");
}

static void fd_key4_during_recovery(void)
{
    fd_regular_load();
    vision.lower.available=0;
    move();
    for (unsigned i=0;i<FD_VOTES;++i) {
        fd_test_pose(gx(),150,dock_yaw()); fd_camera(&vision.lower,0); move();
    }
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward==-50);
    key_press(key4_Pin);
    assert(step==0 && mission.outcome==FD_INTERRUPTED);
    stopped();
    move(); stopped();
    puts("PASS: KEY4 immediately interrupts the 15 cm recovery and clears motion");
}

static void fd_drop_pose(FdPoint here,float yaw)
{
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,0);
    fd_camera(&vision.lower,0);
}

static void fd_drop_wait(uint16_t trip,uint8_t seen)
{
    const float yaw=dock_yaw();
    const FdPoint start={gx(),150},back={gx(),150+15*outward()};
    const uint8_t home=206,chase=203;
    fd_regular_load();
    mission.trip=trip;
    fd_start_home(FD_LOAD_CONFIRMED);
    fd_test_pose(start.x,start.y,yaw);
    fd_camera(&vision.upper,0); fd_lower_green();
    move();
    assert(step==home && task_info.inside_frames);

    for (unsigned i=0;i<FD_VOTES;++i) {
        fd_drop_pose(start,yaw);
        move();
        if (i+1U<FD_VOTES) assert(step==home && Motor_DriveEnabled());
    }
    assert(step==111 && mission.reason==FD_RECOVER_REVERSE && mission.loaded &&
           !task_info.inside_frames && body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    fd_drop_pose((FdPoint){start.x,start.y+14.9f*outward()},yaw);
    move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward<0);
    fd_drop_pose(back,yaw);
    move(); stopped();
    assert(step==111 && mission.reason==FD_RECOVER_LOOK && mission.recovery==FD_RECOVERY_SETTLE);

    fd_drop_pose(back,yaw);
    move(); stopped();
    assert(mission.recovery==FD_RECOVERY_RECHECK);

    fd_drop_pose(back,yaw);
    vision.lower.age_ms=41;
    move(); stopped();
    assert(step==111 && mission.loaded && !task_info.outside_frames);
    fd_drop_pose(back,yaw);
    move(); stopped();
    assert(step==chase && mission.recovery==FD_RECOVERY_DROP_FIND && mission.reason==FD_RECOVER_EMPTY &&
           !mission.loaded && !mission.released_count && servo_angle==FD_EMPTY_CLAW_DEG);

    fd_drop_pose(back,yaw);
    move(); stopped();
    assert(step==chase && mission.reason==FD_RECOVER_EMPTY);
    if (!seen) {
        tick=mission.entered+459U;
        fd_drop_pose(back,yaw);
        move(); stopped();
        assert(step==chase && mission.now-mission.entered==499U);
        ++tick;
        move(); stopped();
        assert(step==205 && mission.recovery==FD_RECOVERY_IDLE);
        move(); stopped();
        assert(step==201);
    } else {
        const FdPoint green=mission.selected;
        fd_drop_pose(back,yaw);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
        move();
        assert(step==chase && mission.reason==FD_VISIBLE_OBJECT && mission.target_kind==VISION_GREEN &&
               mission.recovery==FD_RECOVERY_IDLE && mission.now-mission.entered<500U &&
               fd_dist(mission.selected,green)<.2f && body_motion.target_forward>0);
    }
    assert(mission.trip==trip && !mission.released_count);
    key_press(key4_Pin); stopped();
    fd_wire_log(seen?"FIRST_DROP_SEEN":trip==1?"FIRST_DROP_WAIT":"LATER_DROP_WAIT");
    if (seen) puts("PASS: first-trip drop resumes chase immediately on a visible green during the wait");
    else printf("PASS: trip %u drop stays still at 499 ms and exits to 205 then 201 at 500 ms\n",
                (unsigned)trip);
}

static void fd_colour_corridor(void)
{
    const FdPoint a={100,140},b={210,140};
    const VisionKind kinds[]={VISION_GREEN,VISION_BLACK,VISION_ORANGE,VISION_BLUE};
    unsigned i;
    fd_fixture();
    fd_test_pose(a.x,a.y,90);
    for(i=0;i<sizeof(kinds)/sizeof(kinds[0]);++i) {
        fd_camera(&vision.upper,2);
        fd_item(&vision.upper,0,VISION_GREEN,b.x,b.y,0);
        fd_item(&vision.upper,1,kinds[i],155,kinds[i]==VISION_BLUE?141.1f:145.1f,0);
        mission.now=tick; field_material_map.count=field_material_map.first_current=0; fd_upper();
        assert(!fd_block_in_segment(a,b,0,&vision.upper.objects[0]));
        fd_camera(&vision.upper,2);
        fd_item(&vision.upper,0,VISION_GREEN,b.x,b.y,0);
        fd_item(&vision.upper,1,kinds[i],155,kinds[i]==VISION_BLUE?140.9f:144.9f,0);
        field_material_map.count=field_material_map.first_current=0; fd_upper();
        if (kinds[i]==VISION_GREEN) {
            assert(!fd_block_in_segment(a,b,0,&vision.upper.objects[0]));
            assert(fd_block_in_segment(a,b,1,&vision.upper.objects[0]) && mission.block_kind==VISION_GREEN);
        } else {
            assert(fd_block_in_segment(a,b,0,&vision.upper.objects[0]) && mission.block_kind==kinds[i]);
        }
    }
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_GREEN,b.x,b.y,0);
    fd_item(&vision.upper,1,VISION_GREEN,b.x-.1f,b.y,0);
    field_material_map.count=field_material_map.first_current=0; fd_upper();
    assert(!fd_block_in_segment(a,b,0,&vision.upper.objects[0]));
    assert(fd_motion_route(b,0,VISION_GREEN,NULL,FD_BRAKE).mode==FD_DIRECT);
    assert(fd_block_in_segment(a,b,0,NULL) && mission.block_kind==VISION_GREEN);
    puts("PASS: pickup corridors ignore same-kind materials with or without a live target; loaded and untargeted routes still check them");

    fd_camera(&vision.upper,3);
    fd_item(&vision.upper,0,VISION_GREEN,155,140,0);
    fd_item(&vision.upper,1,VISION_BLACK,155,140-FD_DETOUR_OFFSET_CM,0);
    fd_item(&vision.upper,2,VISION_BLACK,155,140+FD_DETOUR_OFFSET_CM,0);
    fd_upper();
    const FdRoute detour=fd_motion_route(b,0,VISION_BLACK,NULL,0);
    assert(detour.mode==FD_LEFT || detour.mode==FD_RIGHT);
    assert(fd_pickup_blockers(a,b,VISION_BLACK,NULL,NULL)==1);
    assert(fd_motion_route(b,0,VISION_BLACK,NULL,0).mode==detour.mode);
    mission.target_kind=VISION_BLACK;
    mission.selected=b;
    mission.encounter.via=detour.waypoint;
    assert(fd_execute_bypass(NULL));
    puts("PASS: same-kind materials on both detour points do not block planning or bypass execution");
}

static void fd_key4_all_stages(void)
{
    uint8_t phase;
    for (phase=FD_START_CENTER;phase<=FD_START_REVERSE;++phase) {
        fd_start_fixture();
        mission.stage=step=phase;
        Motor_SetDriveEnabled(1); body_move(12,2,30); motor_process();
        key_press(key4_Pin);
        assert(step==0 && !mission.owns && mission.outcome==FD_INTERRUPTED && hui_log.sealed);
        stopped();
        move(); stopped();
    }
    for (phase=FD_INIT;phase<=FD_SEARCH;++phase) {
        fd_fixture();
        mission.stage=step=phase;
        Motor_SetDriveEnabled(1); body_move(12,2,30); motor_process();
        key_press(key4_Pin);
        assert(step==0 && !mission.owns && mission.outcome==FD_INTERRUPTED && hui_log.sealed);
        stopped();
        move();stopped();
    }
    for (phase=FD_SELECT;phase<=FD_SEARCH;++phase) {
        fd_fixture();
        mission.trip=3;
        mission.stage=phase;
        step=fd_public_stage(phase);
        assert(step>=201 && step<=210);
        Motor_SetDriveEnabled(1); body_move(12,2,30); motor_process();
        key_press(key4_Pin);
        assert(step==0 && !mission.owns && mission.outcome==FD_INTERRUPTED && hui_log.sealed);
        stopped();
        move(); stopped();
    }
    puts("PASS: KEY4 interrupts each first-trip or weighted-trip stage; motion never restarts");
}

static void fd_uart_frame(const char *role,const VisionObservation *o)
{
    const char *label[]={"NA","green","black","orange","blue","red_casualty_zone",
                         "red_material_zone","blue_casualty_zone","blue_material_zone"};
    char line[900],*tail=line;
    unsigned i;
    tail+=sprintf(tail,"RV4,%s,%lu,%lu,%s,%u",role,(unsigned long)o->frame_id,
                  (unsigned long)o->age_ms,o->count?"ok":"empty",o->count);
    for (i=0;i<o->count;++i) {
        const VisionObject *v=&o->objects[i];
        tail+=sprintf(tail,",%s,%ld,0,%u,%.2f,%ld,%ld,%s,%u,%u,%u",label[v->kind],
                      (long)v->distance_mm,v->in_roi,v->angle,(long)v->x_mm,(long)v->y_mm,
                      label[v->zone_kind],v->inside_valid,v->object_inside,v->in_safety_zone);
    }
    sprintf(tail,"*%04X\n",VSP_Crc16((uint8_t*)line,(uint16_t)(tail-line)));
    for (tail=line;*tail;++tail) {
        vision_rx_byte=(uint8_t)*tail;
        vision_uart_rx_complete(&huart6);
    }
}

static void fd_uart_cameras(void)
{
    fd_uart_frame("upper",&vision.upper);
    fd_uart_frame("lower",&vision.lower);
    vision_process();
    assert(vision.connected && vision.upper.fresh && vision.lower.fresh && vision.bad_packets==0);
}

static void fd_dock_snapshot(HuiKuZone zone,VisionKind cargo,float y)
{
    fd_test_pose(zone.gx,y,dock_yaw());
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,zone.kind,zone.zx,zone.zy,0);
    fd_camera(&vision.lower,1);
    fd_item(&vision.lower,0,cargo,zone.gx,y-20*outward(),1);
}

static void fd_test_black_advance(uint8_t blocked)
{
    const FdPoint start=mission.retreat_origin;
    const float yaw=mission.retreat_yaw;
    const FdPoint end=fd_at(start,yaw,0,FD_BLACK_CARRY_ADVANCE_CM+.05f);
    assert(step==206 && mission.reason==FD_BLACK_CARRY_ADVANCE && !mission.dock_active);
    fd_test_pose(start.x,start.y,yaw/FD_RAD);
    fd_camera(&vision.upper,blocked);
    if (blocked) {
        const FdPoint obstacle=fd_at(start,yaw,0,5);
        fd_item(&vision.upper,0,VISION_BLUE,obstacle.x,obstacle.y,0);
    }
    fd_lower_green();
    vision.lower.objects[0].kind=VISION_BLACK;
    move();
    if (!blocked) {
        assert(step==206 && mission.reason==FD_BLACK_CARRY_ADVANCE &&
               body_motion.target_forward==25 && !body_motion.target_turn && servo_angle==155);
        fd_test_pose(end.x,end.y,yaw/FD_RAD);
        fd_camera(&vision.upper,0); fd_lower_green();
        vision.lower.objects[0].kind=VISION_BLACK;
        move();
    }
    stopped();
    assert(step==206 && mission.reason==FD_LOAD_CONFIRMED && mission.dock_active && servo_angle==155);
}

static void fd_transport_dock(VisionKind cargo)
{
    const HuiKuZone zone=hui_ku_zone(cargo==VISION_ORANGE);
    const float released=zone.gy-FD_INSERT_MAP_CM*outward();
    const uint16_t trip=mission.trip,released_before=mission.released_count;
    const uint8_t first=trip==1;
    const float insert_distance=first?33.0f:42.0f;
    FdPoint velocity;
    if (cargo==VISION_BLACK) fd_test_black_advance(0);
    if (!first && cargo==VISION_ORANGE) {
        HuiKuZone wrong=hui_ku_zone(0);
        fd_dock_snapshot(wrong,cargo,wrong.gy+8*outward());
        /* The visible object is in the mouth only; the only dock is wrong. */
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,wrong.kind,wrong.zx,wrong.zy,0);
        fd_uart_cameras();
        move();
        assert(step==206 && !run.has_reference);
    }
    if (!first) {
        const float approach_cm[]={35,24,20,15,5};
        const float approach_speed[]={75,75,55,30,30};
        for (unsigned i=0;i<sizeof(approach_cm)/sizeof(approach_cm[0]);++i) {
            fd_dock_snapshot(zone,cargo,zone.gy+approach_cm[i]*outward());
            fd_uart_cameras();
            move();
            assert(step==206);
            assert(fabsf(hypotf(body_motion.target_forward,body_motion.target_right)-approach_speed[i])<.01f);
        }
    }
    encoder1.speed=encoder2.speed=encoder3.speed=encoder4.speed=9000;
    fd_dock_snapshot(zone,cargo,zone.gy);
    fd_uart_cameras();
    move();
    assert(mission.stage==FD_INSERT && step==207 && servo_angle==FD_EMPTY_CLAW_DEG);
    assert(mission.plan.kind==FD_NEXT_INSERT &&
           fabsf(mission.plan.next.y-released)<.01f);
    encoder1.speed=encoder2.speed=encoder3.speed=encoder4.speed=0;
    assert(run.zone.kind==zone.kind);
    fd_assert_insert_wheels(0);
    fd_dock_snapshot(zone,cargo,zone.gy-(insert_distance-.1f)*outward()); fd_uart_cameras();
    vision.lower.age_ms=FD_LOWER_AGE_MS+1U;
    move();
    assert(mission.stage==FD_INSERT && servo_angle==FD_EMPTY_CLAW_DEG);
    fd_assert_insert_wheels(0);
    if (!first) {
        fd_lower_cargo((const VisionKind[]){cargo,VISION_BLUE},2);
        move();
        assert(step==207 && mission.loaded && !mission.blocked_blue);
        fd_assert_insert_wheels(0);
    }
    fake_attitude.pitch=-6.0f;
    fd_dock_snapshot(zone,cargo,zone.gy-insert_distance*outward()); fd_uart_cameras(); move();
    fake_attitude.pitch=0.0f;
    assert(mission.stage==FD_RETREAT && mission.release_state==1 && servo_angle==50);
    assert(Motor_DriveEnabled() && body_motion.target_forward==-50);
    assert(!mission.loaded && task_info.held_kind==VISION_NONE &&
           mission.released_count==released_before+1U);
    assert(fabsf(fd_car().y-released)<.01f);
    vision.connected=!first;
    if (!first) fd_lower_cargo((const VisionKind[]){VISION_BLUE},1);
    fd_retreat_clearance(zone.gx,released,dock_yaw());
    assert(!mission.blocked_blue);
    assert(step==208 && body_motion.target_forward==-50);
    fd_test_pose(zone.gx,released+14.9f*outward(),dock_yaw()); move();
    assert(step==208 && body_motion.target_forward==-50);
    fd_test_pose(zone.gx,released+15*outward(),dock_yaw()); move();
    assert(step==209 && Motor_DriveEnabled() && body_motion.target_forward==-50 &&
           fabsf(body_motion.target_turn)>0);
    if (!first) {
        move(); /* The last frame from 208 is still fresh by age. */
        assert(step==209 && !mission.blocked_blue && !mission.lower_ready);
    }
    fd_test_pose(zone.gx,released+17*outward(),dock_yaw()+90);
    if (!first) {
        fd_lower_cargo((const VisionKind[]){VISION_BLUE},1);
        /* A delayed packet has a new ID but was captured during 208. */
        vision.lower.age_ms=tick-mission.lower_resumed_at+1U;
    }
    move();
    velocity=fd_at((FdPoint){0,0},field_map.robot.yaw,body_motion.target_right,body_motion.target_forward);
    assert(step==209 && fabsf(velocity.x)<.01f &&
           fabsf(velocity.y-50*outward())<.01f && fabsf(body_motion.target_turn)>0);
    encoder1.speed=encoder2.speed=encoder3.speed=encoder4.speed=9000;
    fd_test_pose(zone.gx,released+35*outward(),yard_yaw());
    move();
    encoder1.speed=encoder2.speed=encoder3.speed=encoder4.speed=0;
    assert(step==201 && mission.trip==trip+1U && mission.outcome==FD_RUNNING && hui_log.active);
    assert(Motor_DriveEnabled() && fabsf(body_motion.target_forward-50)<.01f &&
           body_motion.target_turn==0);
}

static void fd_black_chase_and_grip(FdPoint object)
{
    fd_test_pose(object.x,object.y-28*outward(),yard_yaw());
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_BLACK,object.x,object.y,0);
    fd_uart_cameras(); move();
    assert(step==203 && mission.pickup_locked && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);

    fd_test_pose(object.x,object.y-22*outward(),yard_yaw());
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    fd_uart_cameras(); move();
    assert(step==203 && mission.reason==FD_ADVANCE_FORWARD && servo_angle==FD_EMPTY_CLAW_DEG &&
           body_motion.target_forward==50);
    fd_test_pose(object.x,object.y-14.1f*outward(),yard_yaw()); move();
    assert(step==203 && body_motion.target_forward==50);
    fd_test_pose(object.x,object.y-13.95f*outward(),yard_yaw());
    fd_lower_green(); vision.lower.objects[0].kind=VISION_BLACK;
    move(); stopped();
    assert(step==204 && mission.grip_pending && servo_angle==155 && Servo_GetAngle()==155);
    fd_wait_for_grip_recheck();
}

static void fd_black_grip_frame(FdPoint object,VisionKind mouth,uint8_t black_still_there)
{
    const FdPoint here=fd_car();
    fd_test_pose(here.x,here.y,field_map.robot.yaw/FD_RAD);
    fd_camera(&vision.upper,black_still_there);
    if (black_still_there) fd_item(&vision.upper,0,VISION_BLACK,object.x,object.y,0);
    fd_camera(&vision.lower,mouth!=VISION_NONE);
    if (mouth!=VISION_NONE) {
        vision.lower.objects[0].kind=mouth;
        vision.lower.objects[0].in_roi=1;
    }
    move();
}

static void fd_pick_visible(VisionKind kind,FdPoint object)
{
    if (kind==VISION_BLACK) {
        fd_black_chase_and_grip(object);
        fd_black_grip_frame(object,VISION_BLACK,0);
        assert(step==206 && mission.loaded && task_info.held_kind==VISION_BLACK);
        return;
    }
    fd_test_pose(object.x,object.y-28*outward(),yard_yaw());
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,kind,object.x,object.y,0);
    fd_uart_cameras(); move();
    assert(servo_angle==FD_EMPTY_CLAW_DEG && mission.pickup_locked &&
           body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    fd_test_pose(object.x,object.y-24*outward(),yard_yaw());
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,kind==VISION_ORANGE?3:1);
    fd_item(&vision.upper,0,kind,object.x,object.y,0);
    fd_item(&vision.lower,0,kind,object.x,object.y-9*outward(),1);
    if (kind==VISION_ORANGE) {
        vision.lower.objects[0].in_safety_zone=1;
        vision.lower.objects[1]=(VisionObject){.kind=VISION_ORANGE,.in_safety_zone=1};
        vision.lower.objects[2].kind=hui_ku_zone(1).kind;
    }
    fd_uart_cameras(); move();
    assert(step==204 && !mission.loaded && task_info.inside_frames==1);
    if (kind==VISION_ORANGE) {
        assert(vision.lower.objects[0].in_safety_zone && vision.lower.objects[1].in_safety_zone);
        puts("PASS: 203 accepts one orange inside the ROI despite the zone flag and a second orange outside the ROI");
    }
    fd_test_pose(object.x,object.y-24*outward(),yard_yaw());
    fd_camera(&vision.lower,0);
    fd_uart_frame("lower",&vision.lower);
    fd_camera(&vision.lower,0);
    fd_uart_frame("lower",&vision.lower);
    vision_process(); move();
    assert(step==204 && mission.grip_pending && servo_angle==FD_LOADED_CLAW_DEG);
    fd_finish_grip_wait();
    assert(step==206 && mission.loaded && task_info.held_kind==kind);
}

static void fd_third_trip_and_finish(void)
{
    const FdPoint here=fd_car(),orange={here.x,here.y+60*outward()};
    FdPoint exit;
    assert(step==201 && mission.trip==3 && mission.released_count==2);
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,3); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,here.x-37,here.y+90*outward(),0);
    fd_item(&vision.upper,1,VISION_BLACK,here.x+42,here.y+124*outward(),0);
    fd_item(&vision.upper,2,VISION_ORANGE,orange.x,orange.y,0);
    fd_uart_cameras(); move();
    assert(step==202 && mission.target_kind==VISION_ORANGE && mission.zone_kind==hui_ku_zone(1).kind);
    assert(fd_dist(mission.selected,orange)<.2f);
    move(); assert(step==203);
    fd_pick_visible(VISION_ORANGE,orange);
    fd_transport_dock(VISION_ORANGE);
    assert(step==201 && mission.trip==4 && mission.released_count==3);

    exit=fd_car();
    fd_test_pose(exit.x,exit.y,yard_yaw());
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    fd_uart_cameras(); move(); assert(step==210);
    assert(mission.search.moving && Motor_DriveEnabled());
    exit=mission.search.next;
    fd_test_pose(exit.x,exit.y,yard_yaw()); fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    fd_uart_cameras(); move();
    assert(!mission.search.moving && body_motion.target_turn==90);
    tick=mission.entered+FD_SCAN_MS-40U;
    fd_test_pose(exit.x,exit.y,yard_yaw()); fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    fd_uart_cameras(); move();
    assert(step==210 && mission.outcome==FD_RUNNING && mission.search.moving && !hui_log.sealed);
    tick=mission.started+FD_ROUND_MS; move(); stopped();
    assert(mission.outcome==FD_PROTECTED && mission.reason==FD_TIMEOUT && hui_log.sealed);

}

static void fd_pick_round_two(uint8_t switch_bay)
{
    const float y=gy()+(FD_EXIT_CM-FD_INSERT_MAP_CM)*outward();
    const FdPoint initial={gx(),y+86*outward()},orange={gx()-12,y+43*outward()};
    FdPoint object;
    uint32_t start,session;
    VisionKind kind=switch_bay?VISION_ORANGE:VISION_BLACK;
    fd_regular_load();
    start=mission.started; session=hui_log.session;
    /* Remove the artificial orange from the generic first-pickup fixture. */
    field_material_map.count=field_material_map.first_current=0;
    if (!vision_opened) assert(vision_init());
    VSP_Init(&receiver);
    fd_transport_dock(VISION_GREEN);
    assert(mission.started==start && hui_log.session==session);
    fd_test_pose(gx(),y,yard_yaw()); fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,switch_bay?VISION_GREEN:VISION_BLACK,initial.x,initial.y,0);
    fd_uart_cameras(); move();
    assert(step==202 && mission.target_kind==(switch_bay?VISION_GREEN:VISION_BLACK));
    move(); assert(step==203);
    if (switch_bay) {
        fd_test_pose(gx(),y,yard_yaw());
        fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,initial.x,initial.y,0);
        fd_item(&vision.upper,1,VISION_ORANGE,orange.x,orange.y,0);
        fd_uart_cameras(); move();
        assert(step==203 && mission.target_kind==VISION_GREEN && mission.seen_alternative==1);
        move(); assert(step==203 && mission.seen_alternative==1);
        fd_test_pose(gx(),y,yard_yaw());
        fd_camera(&vision.upper,2);fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,initial.x,initial.y,0);
        fd_item(&vision.upper,1,VISION_ORANGE,orange.x,orange.y,0);
        fd_uart_cameras(); move();
        assert(step==202 && mission.target_kind==VISION_ORANGE && mission.zone_kind==hui_ku_zone(1).kind);
        move(); assert(step==203);
    }
    object=switch_bay?orange:initial;
    fd_pick_visible(kind,object);
    fd_transport_dock(kind);
    fd_third_trip_and_finish();
    assert(mission.started==start && hui_log.session==session && mission.released_count==3);
    fd_wire_log(switch_bay?"SECOND":"BLACK");
    printf("PASS: KEY3 normal entry -> %s -> third weighted delivery -> 210 scan and stop\n",
           switch_bay?"two-frame green-to-orange reroute and casualty delivery":"black and material delivery");
}

static void fd_later_trip_timeout(void)
{
    fd_fixture();
    mission.trip=3; mission.released_count=2;
    mission.stage=FD_CHASE; step=203;
    Motor_SetDriveEnabled(1); body_move(50,0,0);
    tick=mission.started+FD_ROUND_MS;
    move(); stopped();
    assert(mission.outcome==FD_PROTECTED && mission.reason==FD_TIMEOUT && hui_log.sealed);
    puts("PASS: the third trip still stops at the original 180 second deadline");
}

static void fd_second_weights(void)
{
    FdChoice green=no_choice,orange=no_choice;
    fd_fixture();
    mission.trip=2;
    green.kind=VISION_GREEN; green.value=5; green.probability=.9f; green.seconds=12;
    green.weight=green.probability*green.value/green.seconds;
    orange.kind=VISION_ORANGE; orange.value=15; orange.probability=.9f; orange.seconds=18;
    orange.weight=orange.probability*orange.value/orange.seconds;
    assert(fd_better(orange,green));
    orange.seconds=40; orange.weight=orange.probability*orange.value/orange.seconds;
    assert(fd_better(green,orange));
    mission.now=mission.started+FD_ROUND_MS-1000;
    assert(!fd_score_from(VISION_ORANGE,(FdPoint){gx(),205},2,fd_car(),0,0,NULL,NULL).kind);
    puts("PASS: initial selection ranks expected points per second and rejects infeasible deliveries");
}

/* Start from physical KEY3 and an actual first-green release before introducing a blocker. */
static FdPoint fd_weighted_chase(VisionKind kind,float yaw,float range)
{
    FdPoint goal=fd_at((FdPoint){150,150},yaw*FD_RAD,0,range);
    fd_regular_load();
    field_material_map.count=field_material_map.first_current=0;
    if (!vision_opened) assert(vision_init());
    VSP_Init(&receiver);
    fd_transport_dock(VISION_GREEN);
    fd_test_pose(150,150,yaw);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,kind,goal.x,goal.y,0);
    fd_camera(&vision.lower,0); fd_uart_cameras(); move();
    assert(step==202 && mission.trip==2 && mission.target_kind==kind);
    move(); assert(step==203);
    return goal;
}

static void fd_scene_item(unsigned i,VisionKind kind,float side,float front)
{
    FdPoint p=fd_at(fd_car(),field_map.robot.yaw,side,front);
    fd_item(&vision.upper,i,kind,p.x,p.y,0);
}

static void fd_block_scene(VisionKind target,FdPoint goal,VisionKind obstacle,float front,
                           int flanked,int bias,VisionKind mouth,VisionKind alternative)
{
    unsigned n=0;
    fd_camera(&vision.upper,(uint8_t)(2+4*flanked+(bias!=0)+(alternative!=VISION_NONE)));
    fd_item(&vision.upper,n++,target,goal.x,goal.y,0);
    fd_scene_item(n++,obstacle,0,front);
    if (flanked) {
        fd_scene_item(n++,VISION_BLUE,-FD_DETOUR_OFFSET_CM,front);
        fd_scene_item(n++,VISION_BLUE,FD_DETOUR_OFFSET_CM,front);
        fd_scene_item(n++,VISION_BLUE,-FD_BYPASS_OFFSET_CM,front);
        fd_scene_item(n++,VISION_BLUE,FD_BYPASS_OFFSET_CM,front);
    }
    if (bias) fd_scene_item(n++,VISION_BLUE,bias*46.0f,42);
    if (alternative) fd_scene_item(n++,alternative,-32,25);
    fd_camera(&vision.lower,mouth!=VISION_NONE);
    if (mouth) {
        vision.lower.objects[0].kind=mouth;
        vision.lower.objects[0].in_roi=1;
    }
    fd_uart_cameras();
}

static void fd_block_send_test(void)
{
    FdPoint goal=fd_weighted_chase(VISION_GREEN,0,52);
    fd_test_pose(150,150,0);
    fd_block_scene(VISION_GREEN,goal,VISION_BLACK,18,0,0,VISION_BLACK,VISION_NONE);
    move(); stopped();
    assert(step==204 && mission.target_kind==VISION_BLACK && mission.zone_kind==hui_ku_zone(0).kind);
    assert(mission.grip_pending && !mission.loaded &&
           servo_angle==SERVO_BLACK_GRIP_DEG);
    tick+=19; move(); stopped();
    assert(step==204 && mission.grip_pending && !task_info.inside_frames);
    fd_wait_for_grip_recheck();
    fd_black_grip_frame(mission.selected,VISION_BLACK,0);
    assert(step==206 && mission.loaded && task_info.held_kind==VISION_BLACK && mission.released_count==1);
    fd_test_black_advance(1);
    key_press(key4_Pin); fd_wire_log("BLOCK_A");
    puts("PASS: a black block in the mouth takes over immediately and still needs fresh grip evidence");
}

static void fd_blue_mouth_swing(int bias,uint8_t interrupted_stage)
{
    const float entry=interrupted_stage==FD_TURN?dock_yaw():(bias<0?170.0f:0);
    const int direction=bias<0?1:-1;
    const VisionKind blue[]={VISION_BLUE,VISION_ORANGE};
    const FdPoint goal=fd_weighted_chase(VISION_ORANGE,entry,52);
    if (interrupted_stage==FD_TURN) {
        const FdPoint origin=fd_at((FdPoint){150,150},entry*FD_RAD,0,FD_EXIT_REVERSE_CM+.1f);
        fd_test_pose(150,150,entry);
        fd_camera(&vision.lower,0);
        mission.retreat_origin=origin;
        mission.retreat_yaw=entry*FD_RAD;
        mission.release_state=1;
        fd_state(FD_RETREAT,FD_INSERT_PITCH_REACHED);
        move();
        assert(step==209);
    }
    fd_test_pose(150,150,entry);
    fd_block_scene(VISION_ORANGE,goal,VISION_GREEN,18,1,bias,VISION_NONE,VISION_NONE);
    fd_lower_cargo(blue,2);
    move();
    assert(step==112 && mission.encounter.blue_swing_resume && mission.encounter.direction==direction &&
           mission.reason==FD_SWING_OUT && servo_angle==FD_EMPTY_CLAW_DEG);
    assert(body_motion.target_forward==0 && body_motion.target_right==0 &&
           body_motion.target_turn==direction*270.0f);
    assert(!mission.loaded && task_info.held_kind==VISION_NONE && mission.released_count==1);

    const uint32_t phase_started=mission.encounter.phase_tick;
    move();
    assert(mission.encounter.phase_tick==phase_started); /* The same blue frame cannot restart the swing. */
    fd_test_pose(150,150,entry+direction*135);
    fd_lower_cargo(blue,2); move();
    assert(mission.reason==FD_SWING_BACK && body_motion.target_turn==-direction*270.0f);
    fd_test_pose(150,150,entry); move(); stopped();
    assert(mission.reason==FD_CLEAR_SWING_SETTLE);
    fd_test_pose(150,150,entry); move(); stopped();
    assert(mission.reason==FD_CLEAR_SWING_VERIFY);
    if (interrupted_stage==FD_TURN) {
        const FdPoint backed=fd_at((FdPoint){150,150},entry*FD_RAD,0,-15.1f);
        fd_test_pose(150,150,entry);
        fd_lower_cargo(blue,2); move();
        assert(step==111 && mission.mouth_reverse.cause==FD_SWING_MOUTH_BACK && body_motion.target_forward<0);
        move(); assert(step==111 && body_motion.target_forward<0);
        fd_test_pose(backed.x,backed.y,entry); move(); stopped();
        fd_test_pose(backed.x,backed.y,entry); move(); stopped();
        assert(mission.recovery==FD_RECOVERY_RECHECK);
        fd_test_pose(backed.x,backed.y,entry);
        fd_camera(&vision.lower,0); move(); stopped();
        assert(step==209 && mission.released_count==1);
        key_press(key4_Pin); stopped();
        return;
    }
    const FdPoint here={150,150};
    const FdPoint old=fd_at(here,entry*FD_RAD,0,8);
    const float heading=entry+direction*135.0f;
    const FdPoint displaced=fd_at(here,heading*FD_RAD,0,18);
    mission.selected=old;
    mission.target_lock=(FdPickupTarget){old,28};
    fd_test_pose(here.x,here.y,entry);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0); move();
    assert(step==112 && mission.reason==FD_SWING_FIND_TURN && body_motion.target_turn==direction*135.0f &&
           !body_motion.target_forward && !body_motion.target_right);
    const uint32_t search_started=mission.encounter.phase_tick;
    tick=search_started+959U;
    fd_test_pose(here.x,here.y,heading-direction*10);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0); move();
    assert(step==112 && mission.reason==FD_SWING_FIND_TURN && body_motion.target_turn==direction*135.0f);

    ++tick;
    angle_imu=(heading-(bias<0?0:direction*7))*FD_RAD;
    move(); stopped();
    assert(step==112 && mission.reason==FD_SWING_FIND_LOOK && tick-search_started==1000U);
    move(); stopped();
    assert(step==112 && mission.reason==FD_SWING_FIND_LOOK); /* Pre-stop upper frame. */

    fd_test_pose(here.x,here.y,heading);
    fd_camera(&vision.upper,bias<0?1:0); fd_camera(&vision.lower,0);
    if (bias<0) {
        fd_item(&vision.upper,0,VISION_ORANGE,displaced.x,displaced.y,0);
        field_map.aligned=1; field_map.frame=vision.upper.frame_id; field_map.count=1;
        field_map.points[0]=(FieldPoint){displaced.x,displaced.y,0,29,1};
        assert(fd_dist(old,displaced)>FD_PATH_HALF_CM && fd_dist(old,displaced)<FD_APPROACH_MATCH_CM);
    }
    move(); stopped();
    if (bias<0) {
        assert(step==202 && mission.reason==FD_SWING_TARGET_FOUND && mission.target_lock.track==29 &&
               fd_dist(mission.selected,displaced)<.2f);
    } else {
        tick=mission.encounter.phase_tick+FD_APPROACH_WAIT_MS-40U;
        fd_test_pose(here.x,here.y,heading);
        fd_camera(&vision.upper,0); fd_camera(&vision.lower,0); move(); stopped();
        assert(step==201 && mission.reason==FD_SWING_TARGET_MISSED && fd_route_deferred(VISION_ORANGE,old,28));
    }
    assert(!mission.encounter.blue_swing_resume && mission.released_count==1 && mission.trip==2);
    key_press(key4_Pin); stopped();
    fd_wire_log(bias<0?"SWING_RIGHT":"SWING_TIE");
    puts("PASS: blue in the open claw starts 112 immediately, swings to the less crowded side, and reselects on fresh empty");
}

static void fd_swing_picks_visible(uint8_t first)
{
    const FdPoint here={150,150};
    const float yaw=yard_yaw();
    const VisionKind kind=first?VISION_GREEN:VISION_ORANGE;
    const FdPoint old=fd_at(here,yaw*FD_RAD,8,23);
    const FdPoint visible=fd_at(here,yaw*FD_RAD,-2,24);
    const FdPoint history=fd_at(here,yaw*FD_RAD,0,20);
    fd_fixture();
    mission.trip=first?1:3;
    mission.released_count=mission.trip-1;
    mission.origin=2;
    mission.target_kind=VISION_GREEN;
    mission.target_lock=(FdPickupTarget){old,28};
    mission.selected=old;
    mission.target_switches=FD_MAX_TARGET_SWITCHES;
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,kind,visible.x,visible.y,0);
    fd_camera(&vision.lower,0);
    mission.now=tick;
    mission.encounter.blue_swing_resume=FD_SELECT;
    mission.encounter.review_lower_frame=vision.lower.frame_id;
    fd_swing_phase(FD_CLEAR_SWING_VERIFY);
    field_material_map.count=field_material_map.first_current=1;
    field_material_map.points[0]=(FieldMaterial){history.x,history.y,VISION_GREEN,0,27};
    move(); stopped();
    assert(step==112 && mission.reason==FD_CLEAR_SWING_VERIFY);

    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,first?2:1);
    fd_item(&vision.upper,0,kind,visible.x,visible.y,0);
    if (first) {
        const FdPoint orange=fd_at(here,yaw*FD_RAD,8,22);
        fd_item(&vision.upper,1,VISION_ORANGE,orange.x,orange.y,0);
    }
    fd_camera(&vision.lower,1);
    vision.lower.objects[0].kind=kind; /* Visible just outside the claw. */
    move(); stopped();
    assert(step==202 && mission.reason==FD_SWING_PICK_VISIBLE && mission.target_kind==kind &&
           fd_dist(mission.selected,visible)<.2f && fd_route_deferred(VISION_GREEN,old,28) &&
           mission.zone_kind==hui_ku_zone(kind==VISION_ORANGE).kind);
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,kind,visible.x,visible.y,0);
    fd_camera(&vision.lower,0);
    move();
    assert(step==203 && body_motion.target_forward>0);
    key_press(key4_Pin); stopped();
    fd_wire_log(first?"SWING_NEW_GREEN":"SWING_NEW_ORANGE");
    puts("PASS: swing selects a live feasible target before turning to search again");
}

static void fd_block_clear_test(uint8_t change)
{
    const float yaw=change?90:0;
    const VisionKind target=change?VISION_GREEN:VISION_ORANGE;
    const FdPoint goal=fd_weighted_chase(target,yaw,52);
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    mission.pickup_locked=!change;
    mission.target_switches=3;
    for (unsigned i=0;i<4;++i) {
        fd_test_pose(150,150,yaw);
        fd_block_scene(target,goal,change?VISION_GREEN:VISION_BLUE,18,change,0,
                       VISION_NONE,change?VISION_ORANGE:VISION_NONE);
        if (change) {
            mission.now=tick;
            fd_upper(); first_delivery_observe_lower();
            const FdObstacle block={fd_at(fd_car(),field_map.robot.yaw,0,18),VISION_GREEN,0,0};
            fd_choose_block(block,(FdMouth){VISION_NONE,0,0},0,&vision.upper.objects[0]);
        } else move();
        if (mission.encounter.action==(change?FD_OTHER:FD_BYPASS) || (change && mission.target_kind==VISION_ORANGE)) break;
    }
    if (change) {
        assert(step==202 && mission.target_kind==VISION_ORANGE && Motor_DriveEnabled());
        assert(mission.target_switches==4 && !mission.target_route_failed);
    } else {
        assert(step==203 && mission.target_kind==VISION_ORANGE && mission.encounter.action==FD_BYPASS);
        assert(fabsf(body_motion.target_right)>0 && mission.plan.kind==FD_NEXT_POINT);
        assert(mission.target_switches==3 && !mission.target_route_failed);
    }
    key_press(key4_Pin); fd_wire_log(change?"BLOCK_D":"BLOCK_B");
    puts("PASS: empty-mouth route blocker is handled by B or D without a swing");
}

static void fd_swing_key4(void)
{
    FdPoint goal=fd_weighted_chase(VISION_ORANGE,0,52);
    fd_test_pose(150,150,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_GREEN,18,1,0,VISION_BLUE,VISION_NONE);
    move(); assert(step==112);
    key_press(key4_Pin); stopped();
    assert(!first_delivery_controls() && mission.outcome==FD_INTERRUPTED && servo_angle==50);
    move(); assert(step==0); stopped();
    puts("PASS: physical KEY4 interrupts 112 without a later return or load");
}

static void fd_blocked_only_target(void)
{
    const FdPoint goal={150,202};
    fd_regular_load();
    field_material_map.count=field_material_map.first_current=0;
    if (!vision_opened) assert(vision_init());
    VSP_Init(&receiver); fd_transport_dock(VISION_GREEN);
    assert(step==201 && mission.trip==2);
    fd_test_pose(150,150,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_BLUE,18,1,0,VISION_NONE,VISION_NONE);
    move();
    assert(step==202 && mission.reason==FD_ROUTE_RECHECK);
    stopped();
    fd_test_pose(150,150,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_BLUE,18,1,0,VISION_NONE,VISION_NONE);
    move();
    assert(step==210 && mission.search.moving && mission.encounter.goal_kind==VISION_ORANGE && Motor_DriveEnabled());
    key_press(key4_Pin); stopped();
    puts("PASS: 201 drives to another viewing point when all routes to the only target are blocked");
}

static void fd_lower_cargo(const VisionKind *kinds,unsigned count);

static void fd_mouth_material_takes_over_orange(void)
{
    FdPoint goal=fd_weighted_chase(VISION_ORANGE,0,52);
    const VisionKind materials[]={VISION_GREEN,VISION_BLACK};
    fd_test_pose(150,150,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_BLACK,18,0,0,VISION_NONE,VISION_NONE);
    mission.encounter.action=FD_BYPASS;
    mission.pickup_locked=1;
    fd_lower_cargo(materials,2);
    move();
    assert(step==204 && mission.grip_pending && mission.encounter.action==FD_NO_OPTION &&
           mission.target_kind==VISION_BLACK && mission.partner.kind==VISION_GREEN &&
           mission.zone_kind==hui_ku_zone(0).kind && servo_angle==SERVO_BLACK_GRIP_DEG);
    fd_wait_for_grip_recheck();
    fd_camera(&vision.upper,0);
    fd_lower_cargo(materials,2);
    move();
    assert(step==206 && mission.loaded && mission.grip_count==2 &&
           fd_reverse_distance(fd_car())<FD_RECOVERY_CM);
    key_press(key4_Pin); stopped();
    puts("PASS: legal green and black in the mouth take over a locked orange bypass and verify during reverse");
}

/* The saved goal, next detection and car pose are the last BLOCK_OPTIONS
 * inputs in the 20:43 and 20:45 field runs on 2026-12-03. */
static void fd_frame_target_case(VisionKind kind,FdPoint car,float yaw,FdPoint saved,
                                 FdPoint measured,uint8_t chase)
{
    const uint16_t trip=kind==VISION_GREEN?2:3;
    float range=fd_dist(car,measured);
    FdPoint neighbour={measured.x-4*(measured.x-car.x)/range,
                       measured.y-4*(measured.y-car.y)/range};
    fd_fixture();
    if (!vision_opened) assert(vision_init());
    VSP_Init(&receiver);
    mission.trip=trip; mission.released_count=trip-1;
    fd_state(FD_SELECT,FD_NEXT_WEIGHTED_TRIP);
    fd_test_pose(car.x,car.y,yaw);
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_BLUE_MATERIAL_ZONE,165,18,0);
    fd_item(&vision.upper,1,kind,saved.x,saved.y,0);
    fd_camera(&vision.lower,0); fd_uart_cameras(); move();
    assert(step==202 && mission.target_kind==kind && fd_dist(mission.selected,saved)<.15f);
    if (chase) { move(); assert(step==203); }

    fd_test_pose(car.x,car.y,yaw);
    fd_camera(&vision.upper,2); /* The same target now occupies slot 0 rather than 1. */
    fd_item(&vision.upper,0,kind,measured.x,measured.y,0);
    fd_item(&vision.upper,1,VISION_BLUE_MATERIAL_ZONE,165,18,0);
    fd_camera(&vision.lower,0); fd_uart_cameras(); move();
    assert(step==203 && !mission.encounter.goal_kind && mission.target_kind==kind);
    assert(fd_dist(mission.selected,measured)<.15f);
    move(); assert(step==203 && Motor_DriveEnabled());

    if (chase) {
        const VisionKind other=kind==VISION_GREEN?VISION_ORANGE:VISION_GREEN;
        mission.pickup_locked=1; mission.target_lock.track=0; mission.target_lock.point=measured;
        fd_test_pose(car.x,car.y,yaw);
        fd_camera(&vision.upper,2); /* Slot 0 is now a genuinely separate block. */
        fd_item(&vision.upper,0,kind,neighbour.x,neighbour.y,0);
        fd_item(&vision.upper,1,kind,measured.x,measured.y,0);
        fd_camera(&vision.lower,0); fd_uart_cameras(); move();
        assert(step==203 && mission.route==FD_DIRECT && !mission.encounter.goal_kind);
        fd_test_pose(car.x,car.y,yaw);
        fd_camera(&vision.upper,2);
        fd_item(&vision.upper,0,other,neighbour.x,neighbour.y,0);
        fd_item(&vision.upper,1,kind,measured.x,measured.y,0);
        fd_camera(&vision.lower,0); fd_uart_cameras(); move();
        assert(mission.encounter.block.kind==other && mission.encounter.block.upper_slot==1 &&
               mission.encounter.block.frame==vision.upper.frame_id);
        assert(fd_dist(mission.encounter.block.p,neighbour)<.15f &&
               fd_dist(mission.encounter.goal,measured)<.15f);
        if (mission.reason==FD_ROUTE_RECHECK) {
            fd_test_pose(car.x,car.y,yaw);
            fd_camera(&vision.upper,2);
            fd_item(&vision.upper,0,other,neighbour.x,neighbour.y,0);
            fd_item(&vision.upper,1,kind,measured.x,measured.y,0);
            fd_camera(&vision.lower,0); fd_uart_cameras(); move();
            assert(step!=112);
        }
    }
    key_press(key4_Pin);
    if (chase) fd_wire_log(kind==VISION_GREEN?"TARGET_FRAME_GREEN":"TARGET_FRAME_ORANGE");
    printf("PASS: %s %.2f cm target shift in %s, no self-block%s\n",
           kind==VISION_GREEN?"green":"orange",fd_dist(saved,measured),
           chase?"203":"202",chase?", only the different-kind neighbour 4 cm ahead blocks":"");
}

static void fd_field_target_frames(void)
{
    uint8_t chase;
    for (chase=0;chase<=1;++chase) {
        fd_frame_target_case(VISION_GREEN,(FdPoint){170.49501f,91.46687f},-19.14994f,
                             (FdPoint){160.59045f,127.97572f},(FdPoint){161.19386f,126.93730f},chase);
        fd_frame_target_case(VISION_ORANGE,(FdPoint){132.12250f,70.22537f},1.34012f,
                             (FdPoint){129.07570f,143.00238f},(FdPoint){129.60118f,143.29156f},chase);
    }
}

static void fd_material_slots(void)
{
    FieldMaterialMap *map=&field_material_map;
    fd_fixture();
    fd_test_pose(150,150,0); fd_camera(&vision.upper,3);
    fd_item(&vision.upper,0,VISION_BLUE_MATERIAL_ZONE,165,18,0);
    fd_scene_item(1,VISION_GREEN,0,50); fd_scene_item(2,VISION_ORANGE,13,70);
    mission.now=tick; fd_upper(); field_map_update(&vision.upper,tick);
    assert(map->count==2 && !map->first_current);
    assert(fd_material_item(0)==&vision.upper.objects[1] && fd_material_item(1)==&vision.upper.objects[2]);
    field_map_forget_material(VISION_GREEN,map->points[0].track_id,map->points[0].x,map->points[0].y,tick);
    assert(map->count==1 && fd_material_item(0)==&vision.upper.objects[2]);
    fd_test_pose(150,150,180); fd_camera(&vision.upper,1);
    fd_scene_item(0,VISION_GREEN,0,48); mission.now=tick; fd_upper();
    assert(fd_material_item(0)==NULL);
    field_map_update(&vision.upper,tick);
    assert(map->first_current==1 && fd_material_item(0)==NULL && fd_material_item(1)==&vision.upper.objects[0]);
    puts("PASS: filtered and compacted material entries keep their own frame slot; history has no live slot");
}

/* Pose and target from 32.323 s with a synthetic lower frame. */
static void fd_field_mouth_A(uint8_t no_upper)
{
    FdPoint here={130.29163f,86.63440f},orange={170.71341f,137.97275f};
    float yaw=38.69028f;
    fd_weighted_chase(VISION_ORANGE,0,52);
    mission.trip=4; mission.released_count=3;
    if (RETURN_TEAM==VISION_RED) {
        here=(FdPoint){300-here.x,300-here.y};
        orange=(FdPoint){300-orange.x,300-orange.y};
        yaw+=180;
    }
    mission.selected=orange;
    mission.target_lock.point=orange;
    field_material_map.count=field_material_map.first_current=0;
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
    vision.upper.objects[1].kind=VISION_BLUE;
    if (no_upper) vision.upper.available=vision.upper.fresh=0;
    fd_lower_green();
    vision.lower.objects[0].in_safety_zone=1;
    move();
    assert(step==204 && mission.target_kind==VISION_GREEN &&
           mission.zone_kind==hui_ku_zone(0).kind && mission.grip_pending);
    key_press(key4_Pin);
    fd_wire_log(no_upper?"FIELD_A_NO_UPPER":"FIELD_A_32323");
}

static void fd_search_empty_frame(FdPoint p)
{
    fd_test_pose(p.x,p.y,0);
    vision.connected=1;
    fd_camera(&vision.upper,0);
    fd_camera(&vision.lower,0);
    move();
}

static FdPoint fd_integrate_search(FdPoint from)
{
    unsigned i;
    for (i=0;mission.search.moving && i<100;++i) {
        assert(step==210 && Motor_DriveEnabled() && body_motion.target_turn==0);
        from=fd_at(from,0,body_motion.target_right*.04f,body_motion.target_forward*.04f);
        fd_search_empty_frame(from);
    }
    assert(i && i<100 && step==210 && body_motion.target_turn==90);
    return from;
}

static void fd_all_options_rejected(void)
{
    FdPoint goal=fd_weighted_chase(VISION_ORANGE,0,52);
    FdPoint start={150,150},first,next;
    const uint32_t round=mission.started,session=hui_log.session;
    field_material_map.count=field_material_map.first_current=0;
    fd_test_pose(start.x,start.y,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_BLUE,18,1,0,VISION_NONE,VISION_NONE);
    move(); stopped();
    assert(step==203 && mission.reason==FD_ROUTE_RECHECK);
    move(); stopped();
    assert(step==203 && mission.reason==FD_ROUTE_RECHECK);
    fd_test_pose(start.x,start.y,0);
    fd_block_scene(VISION_ORANGE,goal,VISION_BLUE,18,1,0,VISION_NONE,VISION_NONE);
    move();
    assert(step==210 && mission.search.moving && Motor_DriveEnabled());
    assert(mission.plan.kind==FD_NEXT_POINT && fd_dist(start,mission.search.next)>15);
    first=fd_integrate_search(start);
    assert(fd_dist(start,first)>15);
    for (unsigned i=0;i<FD_SCAN_MS/40;++i) fd_search_empty_frame(first);
    assert(!mission.search.moving);
    fd_search_empty_frame(first);
    assert(step==210 && mission.search.moving && Motor_DriveEnabled());
    next=fd_integrate_search(first);
    assert(fd_dist(first,next)>15);
    fd_test_pose(next.x,next.y,0);
    fd_camera(&vision.upper,1);
    fd_scene_item(0,VISION_BLACK,0,35);
    fd_camera(&vision.lower,0); move();
    assert(step==202 && mission.target_kind==VISION_BLACK && Motor_DriveEnabled());
    move(); assert(step==203);
    move(); assert(Motor_DriveEnabled());
    assert(mission.started==round && hui_log.session==session && !hui_log.sealed);
    key_press(key4_Pin);
    fd_wire_log("BLOCK_D_SEARCH");
    puts("PASS: zero-score D drives to two observation points and then chases a new target in the same round");
}

static void fd_blue_right_bypass(void)
{
    const FdPoint orange=fd_weighted_chase(VISION_ORANGE,0,62);
    const FdPoint here={150,150};
    FdPoint via;
    unsigned i;
    move(); assert(Motor_DriveEnabled() && body_motion.target_forward>0);
    fd_test_pose(here.x,here.y,0);
    fd_camera(&vision.upper,4);
    fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
    fd_scene_item(1,VISION_BLUE,0,30);
    fd_scene_item(2,VISION_BLUE,-FD_DETOUR_OFFSET_CM,30);
    fd_scene_item(3,VISION_BLUE,-FD_BYPASS_OFFSET_CM,30);
    fd_camera(&vision.lower,0);
    htim1.compare[0]=323; /* Any drive-disable, even within one call, erases this. */
    move();
    assert(step==203 && mission.encounter.action==FD_BYPASS && Motor_DriveEnabled());
    via=mission.encounter.via;
    assert(fabsf(via.x-here.x-16.0f)<.1f && body_motion.target_right>0 && htim1.compare[0]==323);
    for (i=0;i<5;++i) {
        fd_test_pose(here.x,here.y,0);
        fd_camera(&vision.upper,4);
        fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
        fd_scene_item(1,VISION_BLUE,0,30);
        fd_scene_item(2,VISION_BLUE,-FD_DETOUR_OFFSET_CM,30);
        fd_scene_item(3,VISION_BLUE,-FD_BYPASS_OFFSET_CM,30);
        fd_camera(&vision.lower,0); move();
        assert(Motor_DriveEnabled() && htim1.compare[0]==323 && fd_dist(mission.encounter.via,via)<.01f);
        assert(body_motion.target_right>0);
    }
    fd_test_pose(here.x,here.y,0);
    fd_camera(&vision.upper,4);
    fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
    fd_scene_item(1,VISION_BLUE,0,30);
    fd_scene_item(2,VISION_BLUE,FD_DETOUR_OFFSET_CM,30);
    fd_scene_item(3,VISION_BLUE,FD_BYPASS_OFFSET_CM,30);
    fd_camera(&vision.lower,0); move();
    assert(mission.encounter.action==FD_BYPASS && mission.encounter.via.x<here.x);
    assert(body_motion.target_right<0 && htim1.compare[0]==323);
    key_press(key4_Pin);
    fd_wire_log("BLOCK_RIGHT_CONTINUOUS");
    puts("PASS: blue blocks left only; B takes right and never clears the active drive");
}

static void fd_dense_route_commit(void)
{
    const FdPoint green=fd_weighted_chase(VISION_GREEN,0,62);
    FdPoint via={0,0};

    for (unsigned i=0;i<6;++i) {
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,5);
        fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
        fd_scene_item(1,VISION_ORANGE,(i%2U)?.9f:0,30);
        fd_scene_item(2,VISION_BLUE,-FD_DETOUR_OFFSET_CM,30);
        fd_scene_item(3,VISION_BLACK,-34,38);
        fd_scene_item(4,VISION_BLUE,-FD_BYPASS_OFFSET_CM,30);
        fd_camera(&vision.lower,0);
        move();
        assert(step==203 && mission.target_kind==VISION_GREEN && Motor_DriveEnabled());
        assert(mission.encounter.action==FD_BYPASS && body_motion.target_right>0);
        if (i) assert(fd_dist(via,mission.encounter.via)<.01f);
        else via=mission.encounter.via;
    }
    key_press(key4_Pin);
    fd_wire_log("DENSE_ROUTE");
    puts("PASS: six dense upper frames keep the viable detour; an orange outside the claw is not option A");
}

static void fd_bypass_faces_selected_target(void)
{
    const FdPoint remembered={150,212},observed={160,212},via={170,180};
    const FdPoint edge={18,150},inward={26,155},edge_via={34,175},edge_goal={42,212};
    const float live_turn=FD_APPROACH_YAW_KP*atan2f(10,62)/FD_RAD;
    const float map_turn=FD_APPROACH_YAW_KP*atan2f(16,57)/FD_RAD;

    fd_fixture();
    mission.trip=2;
    mission.target_kind=VISION_GREEN;
    mission.selected=remembered;
    mission.encounter.via=via;
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_GREEN,observed.x,observed.y,0);
    mission.now=tick; fd_upper();
    assert(fd_execute_bypass(&vision.upper.objects[0]));
    assert(step==203 && Motor_DriveEnabled() && fabsf(body_motion.target_turn-live_turn)<.1f);
    assert(fabsf(body_motion.target_right/body_motion.target_forward-20.0f/30.0f)<.01f);
    assert(fd_dist(mission.selected,remembered)<.01f && fd_dist(mission.plan.next,via)<.01f);

    mission.selected=edge_goal;
    mission.encounter.via=edge_via;
    fd_test_pose(edge.x,edge.y,0); fd_camera(&vision.upper,0);
    mission.now=tick; fd_upper();
    assert(fd_execute_bypass(NULL) && Motor_DriveEnabled());
    assert(body_motion.target_forward>0 && body_motion.target_right>0 && body_motion.target_turn==0);

    fd_test_pose(inward.x,inward.y,0); fd_camera(&vision.upper,0);
    mission.now=tick; fd_upper();
    assert(fd_execute_bypass(NULL) && Motor_DriveEnabled());
    assert(fabsf(body_motion.target_turn-map_turn)<.1f);
    key_press(key4_Pin); stopped();
    puts("PASS: B translates to the waypoint, faces the live target, and resumes mapped heading after clearing the edge");
}

static void fd_blocked_redirect_confirmation(uint8_t at_limit)
{
    fd_weighted_chase(VISION_ORANGE,0,62);
    if (at_limit) mission.target_switches=3;
    for (unsigned i=0;i<4;++i) {
        if (i==2) mission.selected=(FdPoint){1,220}; /* Simulate the current route becoming infeasible. */
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_GREEN,180,210,0);
        fd_camera(&vision.lower,0);
        mission.now=tick;
        fd_upper();
        first_delivery_observe_lower();
        if (i<2) {
            assert(!fd_replace_choice(no_target) && mission.target_kind==VISION_ORANGE);
        } else if (i==2) {
            assert(fd_replace_choice(no_target) && mission.target_kind==VISION_ORANGE &&
                   mission.reason==FD_ROUTE_RECHECK && mission.blocked_route_frames==1);
            stopped();
            fd_upper();
            assert(!fd_replace_choice(no_target) && mission.blocked_route_frames==1);
        } else {
            assert(fd_replace_choice(no_target) && mission.target_kind==VISION_GREEN && step==202);
            assert(mission.target_switches==(at_limit?4:1));
        }
    }
    key_press(key4_Pin);
    puts("PASS: an already-known alternative cannot redirect on the first blocked frame or a duplicate");
}

static void fd_trip_switch_limit(void)
{
    const FdPoint original=fd_weighted_chase(VISION_GREEN,0,63);
    FdPoint target=original;
    for (unsigned i=0;i<=3;++i) {
        target.x=original.x-10.0f*i;
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,target.x,target.y,0);
        field_map.frame=vision.upper.frame_id;
        field_map.aligned=field_map.count=1;
        field_map.points[0]=(FieldPoint){target.x,target.y,0,60+i,1};
        move();
        assert(step==203 && mission.target_switches==i && mission.target_lock.track==60+i);
    }

    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,target.x,target.y,0);
    fd_item(&vision.upper,1,VISION_GREEN,165,195,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=1; field_map.count=2;
    field_map.points[0]=(FieldPoint){target.x,target.y,0,63,1};
    field_map.points[1]=(FieldPoint){165,195,0,64,1};
    move();
    assert(step==203 && mission.target_lock.track==63 && mission.target_switches==3);

    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,target.x+2,target.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=field_map.count=1;
    field_map.points[0]=(FieldPoint){target.x+2,target.y,0,65,1};
    move();
    assert(step==203 && mission.target_lock.track==65 && mission.target_switches==3);

    for (unsigned i=0;i<2;++i) {
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,target.x+2,target.y,0);
        fd_item(&vision.upper,1,VISION_ORANGE,170,195,0);
        field_map.frame=vision.upper.frame_id;
        field_map.aligned=1; field_map.count=2;
        field_map.points[0]=(FieldPoint){target.x+2,target.y,0,65,1};
        field_map.points[1]=(FieldPoint){170,195,0,66,1};
        move();
        assert(step==203 && mission.target_kind==VISION_GREEN && mission.target_switches==3);
    }

    fd_state(FD_SELECT,FD_NO_TARGET);
    field_material_map.count=field_material_map.first_current=0;
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,170,195,0);
    move();
    assert(step==210 && !mission.target_switches && !mission.target_switch_started);

    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,170,195,0);
    move();
    assert(step==202 && mission.target_kind==VISION_GREEN && !mission.target_switches &&
           mission.target_switch_started);
    move();
    assert(step==203 && !mission.target_switches);

    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,165,205,0);
    move();
    assert(step==203 && mission.target_switches==1);
    fd_start_next_trip();
    assert(step==201 && !mission.target_switches && !mission.target_switch_started && !mission.target_route_failed);
    key_press(key4_Pin);
    puts("PASS: same-colour and weighted replacements share the limit; search resets it and the first new target is free");
}

static void fd_lost_old_target_at_switch_limit(uint8_t has_other)
{
    const FdPoint here={118.8f,163.6f};
    const FdPoint old={118.7f,159.5f};
    const FdPoint green={120.6f,136.9f};
    const float yaw=-177.2f;
    uint32_t aimed_at;

    fd_fixture();
    mission.trip=11;
    fd_test_pose(here.x,here.y,yaw);
    mission.now=tick;
    field_material_map.count=field_material_map.first_current=1;
    field_material_map.points[0]=(FieldMaterial){old.x,old.y,VISION_GREEN,0,5};
    fd_apply_choice((FdChoice){.kind=VISION_GREEN,.point=old,.origin=1,.track=5,.route=FD_DIRECT},FD_PICK_ROUTE);
    mission.target_switches=FD_MAX_TARGET_SWITCHES;
    fd_camera(&vision.lower,0);
    fd_camera(&vision.upper,has_other);
    if (has_other) fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    move(); stopped();
    assert(step==202 && mission.approach_aimed && mission.target_lock.track==5);
    aimed_at=mission.approach_aim_at;

    tick=aimed_at+FD_APPROACH_WAIT_MS-41U;
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.lower,0);
    fd_camera(&vision.upper,has_other);
    if (has_other) fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    move(); stopped();
    assert(step==202 && !mission.target_route_failed);
    ++tick;
    move(); stopped();
    assert(step==205 && mission.reason==FD_TARGET_RECHECK_MISSED && mission.target_route_failed);
    assert(fd_route_deferred(VISION_GREEN,old,5));
    move();
    assert(step==201);
    move();
    if (has_other) {
        assert(step==202 && mission.target_kind==VISION_GREEN &&
               fd_dist(mission.selected,green)<.2f && mission.target_switches==FD_MAX_TARGET_SWITCHES+1U);
    } else {
        assert(step==210 && !mission.target_switches && fd_route_deferred(VISION_GREEN,old,5));
    }
    key_press(key4_Pin);
    puts(has_other?"PASS: 202 recheck timeout allows a fourth switch to a visible green":
                   "PASS: 202 recheck timeout with no alternative reaches 210 without picking the old point again");
}

static void fd_route_timeout_scene(FdPoint goal,VisionKind alternative,uint8_t blocked)
{
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,blocked?3:2);
    fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
    fd_item(&vision.upper,1,alternative,180,203,0);
    if (blocked) fd_scene_item(2,VISION_BLUE,0,28);
    fd_camera(&vision.lower,0);
}

static void fd_chase_route_timeout(uint8_t recovered)
{
    const FdPoint goal=fd_weighted_chase(VISION_ORANGE,0,62);
    const FdPoint blocker={150,178};
    uint32_t started;
    unsigned i;
    field_material_map.count=field_material_map.first_current=0;
    mission.encounter.action=FD_BYPASS;
    mission.encounter.tried=1U<<FD_BYPASS;
    mission.encounter.goal_kind=VISION_ORANGE;
    mission.encounter.goal=goal;
    mission.encounter.via=blocker;
    mission.encounter.block=(FdObstacle){blocker,VISION_BLUE,0,0};
    fd_route_timeout_scene(goal,VISION_GREEN,1);
    move(); stopped();
    assert(step==203 && mission.reason==FD_ROUTE_RECHECK);
    started=mission.route_recheck_since;
    for (i=0;i<FD_ROUTE_RECHECK_MS/40U-2U;++i) {
        /* Plausible alternatives alternate, so the blocked detour remains under review. */
        fd_route_timeout_scene(goal,i%2U?VISION_GREEN:VISION_BLACK,1);
        move(); stopped();
        assert(step==203 && mission.reason==FD_ROUTE_RECHECK && mission.route_recheck_since==started);
    }
    tick=started+FD_ROUTE_RECHECK_MS-41U;
    fd_route_timeout_scene(goal,VISION_BLACK,1);
    move(); stopped();
    assert(step==203 && mission.reason==FD_ROUTE_RECHECK && tick-started==399U);
    tick=started+FD_ROUTE_RECHECK_MS-40U;
    fd_route_timeout_scene(goal,VISION_GREEN,!recovered);
    move();
    assert(tick-started==400U);
    if (recovered) {
        assert(step==203 && mission.reason==FD_BLOCK_BYPASS && Motor_DriveEnabled());
    } else {
        stopped();
        assert(step==201 && mission.reason==FD_ROUTE_RECHECK_TIMEOUT && mission.outcome==FD_RUNNING &&
               mission.encounter.action==FD_NO_OPTION && fd_route_deferred(VISION_ORANGE,goal,0));
        fd_route_timeout_scene(goal,VISION_GREEN,1);
        move();
        assert(step==202 && mission.target_kind==VISION_GREEN && mission.outcome==FD_RUNNING);
    }
    key_press(key4_Pin);
    if (!recovered) fd_wire_log("ROUTE_RECHECK_TIMEOUT");
    puts(recovered?"PASS: usable bypass at 400 ms wins over the route recheck timeout":
                   "PASS: failed bypass at 399 ms still waits; at 400 ms it defers the target and reselects in 201");
}

static void fd_route_deferral_scene(FdPoint car,float yaw,FdPoint green,FdPoint orange)
{
    fd_test_pose(car.x,car.y,yaw);
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    fd_item(&vision.upper,1,VISION_ORANGE,orange.x,orange.y,0);
    /* Keep both positions available to planning while neither provides a chase range. */
    vision.upper.objects[0].distance_mm=vision.upper.objects[1].distance_mm=-1;
    fd_camera(&vision.lower,0);
}

static void fd_map_target_does_not_block_itself(void)
{
    const uint8_t red=RETURN_TEAM==VISION_RED;
    const FdPoint car={red?136.42f:163.58f,red?94.08f:205.92f};
    const FdPoint green={red?147.07f:152.93f,red?70.60f:229.40f};
    const FdPoint orange={red?136.80f:163.20f,red?71.00f:229.00f};
    const float yaw=red?168.0f:-12.0f;
    unsigned i;
    fd_fixture();
    mission.trip=8;
    mission.released_count=7;
    field_material_map.count=2;
    field_material_map.first_current=2;
    field_material_map.points[0]=(FieldMaterial){green.x,green.y,VISION_GREEN,0,11};
    field_material_map.points[1]=(FieldMaterial){orange.x,orange.y,VISION_ORANGE,0,12};
    for (i=0;i<12;++i) {
        fd_route_deferral_scene(car,yaw,green,orange);
        move();
        if (i>1) assert(Motor_DriveEnabled());
        if (i>0) {
            assert(step==202 && mission.target_kind==VISION_ORANGE);
            assert(!mission.deferred_route_count && !mission.omitted_count && !mission.search.moving);
        }
    }
    key_press(key4_Pin);
    fd_wire_log("MAP_TARGET_APPROACH");
    puts("PASS: logged map target keeps its approach when same-kind positions lack a chase range");
}

static void fd_no_route_moved_blocker(void)
{
    const FdPoint car={150,150},target={150,203},blocker={150,180};
    unsigned i;
    fd_fixture();
    mission.target_kind=VISION_GREEN;
    mission.selected=target;
    mission.target_lock.track=11;
    fd_test_pose(car.x,car.y,0);
    mission.block_found=1;
    mission.block_kind=VISION_BLUE;
    mission.blocked=blocker;
    fd_defer_current_route(no_target);
    assert(fd_route_deferred(VISION_GREEN,target,11) &&
           !fd_route_deferred(VISION_GREEN,target,12));
    for (i=0;i<4;++i) {
        fd_test_pose(car.x,car.y,0);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_BLUE,blocker.x+(i>=2U?7:0),blocker.y,0);
        if (i==1U) vision.upper.objects[0].position_present=0;
        mission.now=tick;
        fd_upper(); fd_update_deferred_routes();
        assert(fd_route_deferred(VISION_GREEN,target,11)==(i<3U));
        fd_upper(); fd_update_deferred_routes();
        assert(fd_route_deferred(VISION_GREEN,target,11)==(i<3U));
    }
    key_press(key4_Pin);
    puts("PASS: duplicate and coordinate-free frames keep the old route deferred; two fresh views of a moved blocker release it");
}

static void fd_blocked_chase_defers_entry(void)
{
    const FdPoint goal=fd_weighted_chase(VISION_GREEN,0,62);
    const FdObstacle block={{150,180},VISION_BLUE,0,0};
    unsigned i;

    mission.encounter.goal_kind=VISION_GREEN;
    mission.encounter.goal=mission.selected;
    mission.encounter.block=block;
    mission.encounter.tried=1U<<FD_BYPASS;
    for (i=0;i<2;++i) {
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
        fd_camera(&vision.lower,0);
        mission.now=tick;
        fd_upper(); first_delivery_observe_lower();
        assert(fd_best_choice(0).kind==VISION_GREEN);
        fd_choose_block(block,(FdMouth){VISION_NONE,0,0},1,&vision.upper.objects[0]);
    }
    assert(step==210 && fd_route_deferred(VISION_GREEN,goal,0) && !fd_best_choice(0).kind);
    for (i=0;i<3;++i) {
        fd_test_pose(150,150,0);
        fd_camera(&vision.upper,2);
        fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
        fd_item(&vision.upper,1,VISION_BLUE,block.p.x,block.p.y,0);
        fd_camera(&vision.lower,0); move();
        assert(step==210 && fd_route_deferred(VISION_GREEN,goal,0));
    }
    key_press(key4_Pin); stopped();
    puts("PASS: exhausted detour defers the current chase target before D scores alternatives");
}

static void fd_lower_cargo(const VisionKind *kinds,unsigned count)
{
    unsigned i;
    fd_camera(&vision.lower,(uint8_t)count);
    for (i=0;i<count;++i) {
        vision.lower.objects[i].kind=kinds[i];
        vision.lower.objects[i].in_roi=1;
    }
}

static FdPoint fd_lock_weighted_target(VisionKind kind)
{
    const float yaw=yard_yaw();
    const FdPoint goal=fd_weighted_chase(kind,yaw,60);
    fd_test_pose(goal.x,goal.y-28*outward(),yaw);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,kind,goal.x,goal.y,0);
    fd_camera(&vision.lower,0);
    move();
    assert(step==203 && mission.pickup_locked && body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);
    return goal;
}

static void fd_locked_target_reassociates(void)
{
    const FdPoint goal=fd_lock_weighted_target(VISION_GREEN),here=fd_car();
    const FdPoint near={goal.x+3,goal.y},far={near.x,near.y+18*outward()};
    const float yaw=yard_yaw();
    const FdPoint advance_end=fd_at(here,yaw*FD_RAD,0,35.1f);

    mission.target_lock=(FdPickupTarget){goal,31};
    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,near.x,near.y,0);
    fd_item(&vision.upper,1,VISION_GREEN,goal.x+8,goal.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=1; field_map.count=2;
    field_map.points[0]=(FieldPoint){near.x,near.y,0,36,1};
    field_map.points[1]=(FieldPoint){goal.x+8,goal.y,0,31,1};
    mission.now=tick; fd_upper();
    assert(fd_live_target().track==31);

    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,near.x,near.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=field_map.count=1;
    field_map.points[0]=(FieldPoint){near.x,near.y,0,36,1};
    move();
    assert(step==203 && mission.reason==FD_VISIBLE_OBJECT && mission.recovery==FD_RECOVERY_IDLE);
    assert(mission.target_lock.track==36 && fd_dist(mission.target_lock.point,near)<.1f);
    assert(Motor_DriveEnabled() && body_motion.target_forward==TASK_DEFAULT_SPEED_CM_S);

    fd_test_pose(here.x,here.y,yaw);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,far.x,far.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=field_map.count=1;
    field_map.points[0]=(FieldPoint){far.x,far.y,0,38,1};
    move();
    assert(step==203 && mission.reason==FD_ADVANCE_FORWARD && mission.target_lock.track==36);

    fd_test_pose(advance_end.x,advance_end.y,yaw);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    move(); stopped();
    assert(step==201 && mission.reason==FD_ADVANCE_NO_CARGO);
    key_press(key4_Pin); stopped();
    puts("PASS: locked chase keeps an exact ID, accepts a nearby new ID, and reselects if no target returns");
}

static void fd_locked_bypass_keeps_goal(void)
{
    const FdPoint goal=fd_lock_weighted_target(VISION_GREEN);
    const FdPoint here=fd_car();
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,3);
    fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
    fd_scene_item(1,VISION_BLUE,0,14);
    fd_scene_item(2,VISION_ORANGE,23,42);
    fd_camera(&vision.lower,0);
    mission.now=tick; fd_upper(); first_delivery_observe_lower();
    {
        const FdChoice alternative=fd_best_from(0,here,0,NULL);
        const FdChoice current=fd_score_from(VISION_GREEN,goal,2,here,0,0,&vision.upper.objects[0],NULL);
        assert(alternative.kind==VISION_ORANGE && alternative.weight>current.weight);
        /* Restore the new-frame edge for the normal KEY3 entry. */
        mission.upper_seen=0;
    }
    move();
    assert(step==203 && mission.pickup_locked && mission.target_kind==VISION_GREEN &&
           mission.encounter.action==FD_BYPASS && mission.plan.kind==FD_NEXT_POINT && Motor_DriveEnabled());
    assert(!mission.seen_alternative);
    puts("PASS: locked green takes the available detour while higher-value orange is visible");
}

static void fd_bypass_mouth_priority(VisionKind extra,uint8_t locked)
{
    const FdPoint goal=fd_lock_weighted_target(VISION_BLACK);
    const FdPoint here=fd_car();
    const VisionKind mouth[]={VISION_BLACK,extra};
    mission.pickup_locked=locked;
    mission.encounter.action=FD_BYPASS;
    mission.encounter.via=fd_at(here,field_map.robot.yaw,14,12);
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,2);
    fd_item(&vision.upper,0,VISION_BLACK,goal.x,goal.y,0);
    fd_scene_item(1,VISION_ORANGE,23,32);
    fd_lower_cargo(mouth,extra==VISION_NONE?1U:2U);
    move();
    assert(mission.target_kind==VISION_BLACK);
    if (extra==VISION_BLUE) {
        assert(step==112 && mission.encounter.blue_swing_resume && mission.encounter.action==FD_NO_OPTION);
    } else if (extra!=VISION_NONE) {
        assert(step==111 && !mission.grip_pending && servo_angle==FD_EMPTY_CLAW_DEG);
        assert(mission.reason==FD_ADVANCE_WRONG_CARGO && mission.recovery==FD_RECOVERY_ADVANCE_BACK);
        assert(mission.encounter.action==FD_NO_OPTION);
    } else {
        assert(step==204 && mission.reason==FD_GRIP_CLOSING && mission.grip_pending &&
               mission.encounter.action==FD_NO_OPTION);
        move();
        assert(step==204 && mission.grip_pending && servo_angle==SERVO_BLACK_GRIP_DEG);
        fd_wait_for_grip_recheck();
        fd_black_grip_frame(goal,VISION_BLACK,0);
        assert(step==206 && mission.loaded && task_info.held_kind==VISION_BLACK);
    }
    printf("PASS: bypass with current black in ROI and extra kind=%u ends in step %u\n",
           (unsigned)extra,(unsigned)step);
}

static void fd_legal_material_load(VisionKind target,unsigned count,uint8_t mixed)
{
    const float yaw=yard_yaw();
    const FdPoint goal=fd_weighted_chase(target,yaw,60);
    const FdPoint here={150,150};
    const VisionKind extra=mixed?(target==VISION_GREEN?VISION_BLACK:VISION_GREEN):target;
    const VisionKind kinds[]={target,extra,extra};
    const uint16_t mask=(1U<<target)|(1U<<extra);
    const VisionKind received=mixed?VISION_BLACK:target;
    const FdPoint original_bay=mission.goal;
    if (target==VISION_BLACK) {
        fd_black_chase_and_grip(goal);
        const FdPoint pose=fd_car();
        fd_test_pose(pose.x,pose.y,yaw);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_BLACK,goal.x+4.4f,goal.y,0);
        fd_lower_cargo(kinds,count);
        move();
        assert(servo_angle==SERVO_BLACK_GRIP_DEG);
    } else {
        fd_test_pose(here.x,here.y,yaw);
        fd_camera(&vision.upper,0);
        fd_lower_cargo(kinds,count);
        move(); stopped();
        assert(step==204 && mission.grip_pending && !mission.loaded && !mission.recovery);
        assert(mission.target_kind==received && (mixed || fd_dist(mission.selected,goal)<.2f) &&
               !mission.failed_pickup_count && !mission.omitted_count);
        assert(mission.zone_kind==hui_ku_zone(0).kind && fd_dist(mission.goal,original_bay)<.01f);

        fd_wait_for_grip_recheck();
        fd_camera(&vision.upper,0);
        fd_lower_cargo(kinds,count);
        move();
    }
    assert(step==206 && mission.loaded && mission.held_kinds==mask && mission.grip_count==count &&
           task_info.held_kind==received && mission.zone_kind==hui_ku_zone(0).kind &&
           fd_dist(mission.goal,original_bay)<.01f && !mission.failed_pickup_count && !mission.omitted_count);

    if (mixed) {
        fd_test_pose(here.x,here.y,yaw);
        fd_camera(&vision.upper,1); fd_scene_item(0,extra,0,19);
        mission.now=tick; fd_upper();
        assert(fd_block_in_segment(here,fd_at(here,yaw*FD_RAD,0,45),0,NULL));
        assert(!fd_block_in_segment(here,fd_at(here,yaw*FD_RAD,0,45),1,NULL));
        fd_camera(&vision.upper,1); fd_scene_item(0,extra,0,37);
        fd_upper();
        assert(fd_block_in_segment(here,fd_at(here,yaw*FD_RAD,0,45),1,NULL));
    }
    fd_transport_dock(received);
    assert(step==201 && mission.trip==3 && mission.released_count==2 && !mission.held_kinds);
    key_press(key4_Pin);
    if (target==VISION_GREEN && mixed) fd_wire_log("LEGAL_MIXED_CARGO");
    printf("PASS: %u legal materials, target=%u, kinds=%u; fresh grip proof, same material bay, one delivery\n",
           count,target,mask);
}

static void fd_black_recheck_delivers_actual(VisionKind actual,unsigned count)
{
    const FdPoint goal=fd_weighted_chase(VISION_BLACK,yard_yaw(),60);
    const VisionKind cargo[]={actual,actual};
    if (count==2) {
        const VisionKind mixed[]={VISION_GREEN,VISION_BLACK};
        fd_lower_cargo(mixed,2); move(); stopped();
        assert(step==204 && mission.grip_pending && mission.target_kind==VISION_BLACK &&
               mission.partner.kind==VISION_GREEN && servo_angle==155);
        fd_wait_for_grip_recheck();
    } else {
        fd_black_chase_and_grip(goal);
        assert(!mission.partner.kind);
    }
    field_material_map.count=field_material_map.first_current=1;
    field_material_map.points[0]=(FieldMaterial){goal.x,goal.y,VISION_BLACK,0,73};
    mission.target_lock.track=73;

    const FdPoint here=fd_car();
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,0); fd_lower_cargo(cargo,count); move();
    assert(step==206 && mission.loaded && !mission.grip_pending &&
           task_info.held_kind==actual && mission.target_kind==actual &&
           mission.held_kinds==(1U<<actual) && mission.grip_count==count &&
           mission.zone_kind==hui_ku_zone(actual==VISION_ORANGE).kind &&
           servo_angle==135 && Servo_GetAngle()==135);
    assert(field_material_map.count==1 && field_material_map.points[0].track_id==73);
    printf("PASS: a black pickup confirms and delivers %u pieces of kind %u from post-close frames\n",
           count,(unsigned)actual);
}

static void fd_black_recheck_failure(VisionKind wrong)
{
    const FdPoint goal=fd_weighted_chase(VISION_BLACK,yard_yaw(),60);
    fd_black_chase_and_grip(goal);
    fd_black_grip_frame(goal,wrong,0);
    if (wrong==VISION_NONE) {
        const FdPoint back=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-(FD_GRIP_BACK_CM+.05f));
        assert(step==204 && !mission.loaded && mission.reason==FD_GRIP_BACK &&
               servo_angle==SERVO_BLACK_GRIP_DEG);
        fd_test_pose(back.x,back.y,yard_yaw()); move(); stopped();
        assert(mission.reason==FD_GRIP_BACK_SETTLE);
        fd_test_pose(back.x,back.y,yard_yaw()); move();
    }
    if (wrong==VISION_BLUE) {
        assert(step==112 && mission.reason==FD_BLUE_SWING_OPEN &&
               !mission.grip_pending && !mission.loaded && servo_angle==FD_EMPTY_CLAW_DEG);
        stopped();
        return;
    }
    assert(step==111 && !mission.grip_pending && !mission.loaded && servo_angle==FD_EMPTY_CLAW_DEG);
    if (wrong==VISION_NONE) assert(body_motion.target_forward==-FD_RETREAT_SPEED_CM_S);
    else assert(mission.mouth_reverse.cause==FD_MOUTH_WRONG_COLOR);
    printf("PASS: black pickup rejected (mouth=%u), reopened and entered 111\n",(unsigned)wrong);
}

static void fd_black_return_reacts_to_blue(void)
{
    const FdPoint goal=fd_weighted_chase(VISION_BLACK,yard_yaw(),60);
    unsigned i;
    fd_pick_visible(VISION_BLACK,goal);
    fd_test_black_advance(0);
    for (i=0;i<FD_VOTES;++i) {
        const FdPoint here=fd_car();
        fd_test_pose(here.x,here.y,yard_yaw());
        fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
        if (i==FD_VOTES-1U) vision.lower.fresh=0;
        move();
        assert(step==206 && mission.loaded && task_info.held_kind==VISION_BLACK &&
               mission.lower_ready==(i<FD_VOTES-1U) && !mission.blocked_blue && servo_angle==SERVO_BLACK_GRIP_DEG);
    }
    assert(Motor_DriveEnabled());
    const FdPoint here=fd_car();
    const VisionKind blue[]={VISION_BLUE};
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_lower_cargo(blue,1);
    move(); stopped();
    assert(step==112 && mission.reason==FD_BLUE_SWING_OPEN && !mission.dock_active &&
           !mission.loaded && task_info.held_kind==VISION_NONE && servo_angle==FD_EMPTY_CLAW_DEG);
    tick=mission.entered+FD_GRIP_WAIT_MS-41U;
    fd_test_pose(here.x,here.y,yard_yaw());
    move(); stopped();
    assert(mission.reason==FD_BLUE_SWING_OPEN);
    ++tick; move();
    assert(mission.reason==FD_SWING_OUT && body_motion.target_turn!=0);
    key_press(key4_Pin); stopped();
    puts("PASS: black return waits for fresh empty evidence and clears a blue mouth after the servo wait");
}

static void fd_black_requires_fresh_lower_proof(void)
{
    const FdPoint goal=fd_weighted_chase(VISION_BLACK,yard_yaw(),60);
    fd_black_chase_and_grip(goal);
    fd_black_grip_frame(goal,VISION_NONE,0);
    assert(step==204 && mission.grip_pending && !mission.loaded && servo_angle==SERVO_BLACK_GRIP_DEG);

    /* A new packet with exposure from before closing must not confirm the grip. */
    fd_lower_green();
    vision.lower.objects[0].kind=VISION_BLACK;
    vision.lower.age_ms=tick-mission.grip_started;
    move();
    assert(step==204 && mission.grip_pending && !mission.loaded && !task_info.inside_frames);

    /* An upper detection at the original site must not veto positive lower proof. */
    fd_black_grip_frame(goal,VISION_BLACK,1);
    assert(step==206 && mission.loaded && mission.grip_count==1 &&
           task_info.held_kind==VISION_BLACK && servo_angle==SERVO_BLACK_GRIP_DEG &&
           fd_reverse_distance(fd_car())<FD_GRIP_BACK_CM);
    puts("PASS: black confirms from fresh lower ROI at 155 degrees without upper-site evidence");
}

static void fd_illegal_cargo(uint8_t scenario)
{
    VisionKind kinds[4]={VISION_GREEN,VISION_BLACK,VISION_BLACK,VISION_GREEN};
    VisionKind target=scenario==3?VISION_ORANGE:VISION_GREEN;
    unsigned count=scenario==1?4:2;
    if (!scenario) {
        const float yaw=yard_yaw();
        const FdPoint goal=fd_at((FdPoint){150,150},yaw*FD_RAD,0,45);
        fd_fixture();
        fd_test_pose(150,150,yaw);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_GREEN,goal.x,goal.y,0);
        fd_begin_chase((FdTarget){goal,&vision.upper.objects[0],45,0});
        kinds[1]=VISION_GREEN;
    } else {
        fd_weighted_chase(target,yard_yaw(),60);
        if (scenario==2) kinds[0]=VISION_UNKNOWN;
        if (scenario==3) kinds[0]=VISION_ORANGE; /* The orange mouth must contain only orange. */
    }
    fd_lower_cargo(kinds,count);
    move();
    assert(step==111 && mission.reason==FD_ADVANCE_WRONG_CARGO &&
           !mission.loaded && !mission.grip_pending && !task_info.inside_frames &&
           body_motion.target_forward<0);
    key_press(key4_Pin); stopped();
    printf("PASS: illegal load case %u still enters 111\n",scenario);
}

/* Replay the claw recheck from the field log at 18.561 s. */
static void fd_reverse_replay(VisionKind kind)
{
    const FdPoint here={165.2971039f,155.445694f},orange={176.9681244f,172.8511353f};
    const float yaw=51.1399231f,rad=yaw*FD_RAD;
    const FdPoint block=fd_at(here,rad,-4.7880182f,-13.8189697f);
    const FdPoint short_of_end=fd_at(here,rad,0,-14.9f);
    const FdPoint end=fd_at(here,rad,0,-15.02f);
    const FdPoint pickup=fd_at(here,rad,0,FD_GRIP_BACK_CM+.05f);
    unsigned i;
    fd_weighted_chase(VISION_ORANGE,0,52);
    tick=mission.started+18561U-FD_GRIP_WAIT_MS-280U;
    fd_test_pose(pickup.x,pickup.y,yaw);
    fd_camera(&vision.upper,1); fd_item(&vision.upper,0,VISION_ORANGE,orange.x,orange.y,0);
    mission.now=tick;
    fd_begin_chase((FdTarget){orange,&vision.upper.objects[0],20,0});
    fd_state(FD_LOAD,FD_VERIFY_LOAD);
    fd_lower_green(); vision.lower.objects[0].kind=VISION_ORANGE;
    move(); stopped();
    assert(step==204 && mission.grip_pending);

    if (kind==VISION_BLUE) fd_map_blue(block);
    fd_wait_for_grip_recheck();
    for (i=0;i<2;++i) {
        if (i==1) tick=mission.started+18561U-40U;
        fd_test_pose(here.x,here.y,yaw);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,kind,block.x,block.y,0);
        fd_camera(&vision.lower,0);
        if (i==1) {
            mission.now=tick;
            fd_upper();
            const uint8_t blocked=fd_block_in_segment(here,end,0,NULL);
            assert(blocked==(kind!=VISION_BLUE));
            if (blocked) assert(mission.block_kind==kind);
        }
        move();
        if (!i) { assert(step==204 && task_info.outside_frames==1); stopped(); }
    }
    assert(tick-mission.started==18561U && step==111 && mission.reason==FD_PICKUP_REVERSE &&
           mission.recovery==FD_RECOVERY_BACK && !mission.block_found &&
           body_motion.target_forward==-FD_RETREAT_SPEED_CM_S &&
           body_motion.target_right==0 && body_motion.target_turn==0);

    fd_test_pose(short_of_end.x,short_of_end.y,yaw);
    fd_camera(&vision.lower,0); move();
    assert(step==111 && mission.recovery==FD_RECOVERY_BACK && body_motion.target_forward<0);
    fd_test_pose(end.x,end.y,yaw);
    fd_camera(&vision.lower,0); move(); stopped();
    assert(step==203 && mission.reason==FD_PICKUP_REACQUIRE &&
           mission.recovery==FD_RECOVERY_FIND && mission.outcome==FD_RUNNING);
    key_press(key4_Pin); stopped();
    fd_wire_log(kind==VISION_BLUE?"REVERSE_REPLAY_BLUE":"REVERSE_REPLAY_GREEN");
    printf("PASS: rear %s at (-4.79,-13.82) cm in 18.561 s claw recheck replay, 111 completes 15 cm and resumes target search\n",
           kind==VISION_BLUE?"blue":"green");
}

static void fd_clear_jam_swing(uint8_t scenario)
{
    const uint8_t red=RETURN_TEAM==VISION_RED;
    const FdPoint start={red?135.06174f:164.93826f,red?145.46439f:154.53561f};
    const float yaw=2.720017f+(red?180:0),rad=yaw*FD_RAD;
    const FdPoint back=fd_at(start,rad,0,-30.1f);
    const VisionKind jam[]={VISION_ORANGE,VISION_GREEN};
    FdPoint planned;
    float turned;
    uint8_t tried;
    unsigned i;
    fd_weighted_chase(VISION_ORANGE,yaw,60);
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    tick=mission.started+10810U-40U;
    fd_test_pose(start.x,start.y,yaw);
    fd_camera(&vision.upper,0); fd_lower_cargo(jam,2);
    move();
    assert(step==111 && mission.mouth_reverse.cause==FD_MOUTH_MULTIPLE &&
           mission.encounter.action==FD_NO_OPTION && body_motion.target_forward<0);
    planned=mission.encounter.via;
    tried=mission.encounter.tried;

    for (i=1;i<=2;++i) {
        const FdPoint at_stop=fd_at(start,rad,0,-15.05f*i);
        fd_test_pose(at_stop.x,at_stop.y,yaw);
        fd_camera(&vision.upper,0); fd_lower_cargo(jam,2);
        move(); stopped();
        assert(step==111 && mission.mouth_reverse.segment==i && mission.recovery==FD_RECOVERY_SETTLE);

        fd_test_pose(at_stop.x,at_stop.y,yaw);
        move(); stopped();
        assert(step==111 && mission.recovery==FD_RECOVERY_RECHECK);
        fd_test_pose(at_stop.x,at_stop.y,yaw);
        fd_lower_cargo(jam,2);
        move();
        if (i==1) assert(step==111 && mission.mouth_reverse.segment==2 && body_motion.target_forward<0);
    }
    assert(step==112 && !mission.encounter.blue_swing_resume && mission.reason==FD_SWING_OUT &&
           body_motion.target_forward==0 && body_motion.target_right==0 &&
           fabsf(body_motion.target_turn)==FD_SWING_SPEED_DEG_S && servo_angle==FD_EMPTY_CLAW_DEG);
    assert(mission.encounter.action==FD_NO_OPTION && mission.encounter.tried==tried &&
           fd_dist(mission.encounter.via,planned)<.01f);

    turned=yaw+mission.encounter.direction*FD_SWING_ANGLE_DEG;
    fd_test_pose(back.x,back.y,turned);
    fd_lower_cargo(jam,2);
    move();
    assert(step==112 && mission.reason==FD_SWING_BACK &&
           body_motion.target_turn==-mission.encounter.direction*FD_SWING_SPEED_DEG_S);
    if (scenario==2) {
        tick+=FD_WAIT;
        fd_test_pose(back.x,back.y,turned);
        fd_lower_cargo(jam,2); move(); stopped();
        assert(step==112 && mission.reason==FD_CLEAR_SWING_FAILED);
        fd_test_pose(back.x,back.y,turned);
        fd_camera(&vision.lower,0); move(); stopped();
        assert(step==112 && mission.reason==FD_CLEAR_SWING_FAILED);
        key_press(key4_Pin); stopped();
        fd_wire_log("CLEAR_SWING_TIMEOUT");
        puts("PASS: a failed return from the single clear swing stops with no further reverse or swing");
        return;
    }

    fd_test_pose(back.x,back.y,yaw);
    encoder2.speed=9000;
    move(); stopped();
    assert(step==112 && mission.reason==FD_CLEAR_SWING_SETTLE);
    fd_test_pose(back.x,back.y,yaw);
    fd_camera(&vision.lower,0); move(); stopped();
    assert(step==112 && mission.reason==FD_CLEAR_SWING_SETTLE);
    encoder2.speed=0;
    fd_test_pose(back.x,back.y,yaw);
    move(); stopped();
    assert(step==112 && mission.reason==FD_CLEAR_SWING_VERIFY);
    move(); stopped(); /* Same lower frame as the stop. */
    assert(step==112 && mission.reason==FD_CLEAR_SWING_VERIFY);
    fd_test_pose(back.x,back.y,yaw);
    fd_camera(&vision.lower,0); vision.lower.age_ms=tick-mission.encounter.phase_tick+1U;
    move(); stopped(); /* Different frame, but taken before the stop. */
    assert(step==112 && mission.reason==FD_CLEAR_SWING_VERIFY);

    if (!scenario || scenario==3) {
        fd_test_pose(back.x,back.y,yaw);
        fd_lower_cargo(jam,2); move();
        assert(step==111 && mission.mouth_reverse.cause==FD_SWING_MOUTH_BACK &&
               servo_angle==FD_EMPTY_CLAW_DEG && body_motion.target_forward<0);
        const FdPoint cleared=fd_at(back,rad,0,-15.1f);
        fd_test_pose(cleared.x,cleared.y,yaw); move(); stopped();
        fd_test_pose(cleared.x,cleared.y,yaw); move(); stopped();
        assert(mission.recovery==FD_RECOVERY_RECHECK);
        fd_test_pose(cleared.x,cleared.y,yaw);
        fd_camera(&vision.upper,0);
        if (scenario==3) {
            fd_lower_cargo(jam,2); move();
            assert(step==111 && mission.mouth_reverse.segment==2 && body_motion.target_forward<0);
            const FdPoint last=fd_at(cleared,rad,0,-15.1f);
            fd_test_pose(last.x,last.y,yaw); move(); stopped();
            fd_test_pose(last.x,last.y,yaw); move(); stopped();
            fd_test_pose(last.x,last.y,yaw);
            fd_lower_cargo(jam,2); move(); stopped();
            assert(step==111 && mission.outcome==FD_PROTECTED && mission.reason==FD_SWING_MOUTH_BLOCKED);
            puts("PASS: a persistent post-swing jam stops after two 15 cm recovery legs");
            return;
        }
        mission.selected=fd_at(cleared,rad,0,40);
        fd_camera(&vision.upper,1);
        fd_item(&vision.upper,0,VISION_ORANGE,mission.selected.x,mission.selected.y,0);
        fd_camera(&vision.lower,0); move(); stopped();
        assert(step==112 && mission.reason==FD_SWING_FIND_CHECK);
        move(); stopped();
        assert(step==202 && mission.reason==FD_SWING_TARGET_FOUND);
        key_press(key4_Pin); stopped();
        fd_wire_log("CLEAR_SWING_REVERSE");
        puts("PASS: a mixed orange/green jam after swing backs 15 cm and resumes on a new empty frame");
        return;
    }
    fd_test_pose(back.x,back.y,yaw);
    mission.selected=fd_at(back,rad,0,40);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_ORANGE,mission.selected.x,mission.selected.y,0);
    move();
    assert(step==202 && mission.reason==FD_SWING_TARGET_FOUND && !Motor_DriveEnabled() && !mission.encounter.blue_swing_resume &&
           !mission.blocked_blue && mission.trip==2 && mission.released_count==1);
    key_press(key4_Pin); stopped();
    fd_wire_log("CLEAR_SWING_EMPTY");
    puts("PASS: two 15 cm legs, one green/orange clear swing, fresh empty resumes the original target check");
}

static void fd_load_at_switch_limit(uint8_t stage,uint8_t advance)
{
    const VisionKind green[]={VISION_GREEN};
    const VisionKind mixed[]={VISION_GREEN,VISION_ORANGE};
    const uint8_t expected_switches=stage==FD_SEARCH?0:3;
    fd_start_orange_chase();
    mission.target_switches=3;
    if (stage==FD_RECOVER) {
        fd_state(FD_APPROACH,FD_PICK_ROUTE);
        fd_lower_cargo(mixed,2); move();
        assert(step==111 && mission.mouth_reverse.segment==1);
        fd_wrong_mouth_pose(15); move(); stopped();
        fd_wrong_mouth_mark_stopped(15);
        fd_wrong_mouth_pose(15);
    } else {
        fd_state(stage,FD_VISIBLE_OBJECT);
        if (stage==FD_CHASE) {
            mission.encounter.action=FD_BYPASS;
            mission.recovery=advance?FD_RECOVERY_ADVANCE:FD_RECOVERY_IDLE;
        }
        if (stage==FD_SELECT) mission.origin=0;
    }
    fd_lower_cargo(green,1); move();
    assert(step==204 && mission.grip_pending && !mission.loaded && !Motor_DriveEnabled());
    assert(mission.target_kind==VISION_GREEN && servo_angle==FD_LOADED_CLAW_DEG &&
           mission.zone_kind==hui_ku_zone(0).kind && mission.target_switches==expected_switches);
    assert(mission.encounter.action==FD_NO_OPTION);

    const FdPoint here=fd_car();
    tick=mission.grip_started+FD_GRIP_WAIT_MS;
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,0); fd_lower_cargo(green,1); move();
    assert(step==206 && mission.loaded && mission.grip_count==1 && task_info.held_kind==VISION_GREEN);
    assert(mission.target_switches==expected_switches);
    key_press(key4_Pin);
    puts("PASS: legal green at the claw takes priority over pursuit and the target switch limit");
}

static void fd_swing_receive(VisionKind primary,VisionKind mate,uint8_t first,uint8_t delivered)
{
    const VisionKind cargo[]={primary,mate};
    const unsigned count=mate==VISION_NONE?1U:2U;
    fd_fixture();
    mission.trip=first?1U:3U;
    mission.released_count=mission.trip-1U+delivered;
    mission.release_state=delivered;
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,0); fd_camera(&vision.lower,0);
    mission.now=tick;
    mission.encounter.review_lower_frame=vision.lower.frame_id;
    fd_swing_phase(FD_CLEAR_SWING_VERIFY);
    move(); stopped();
    assert(step==112);

    fd_test_pose(150,150,0);
    fd_lower_cargo(cargo,count); move();
    if (first && !delivered && primary!=VISION_GREEN) {
        assert(step==111 && mission.trip==1 && body_motion.target_forward<0);
        key_press(key4_Pin);
        return;
    }
    const unsigned trip=first?1U+delivered:3U+delivered;
    stopped();
    assert(mission.trip==trip && mission.released_count==trip-1U && !mission.release_state);
    assert(step==204 && mission.target_kind==primary && mission.grip_after_clear);
    assert(servo_angle==(primary==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG));
    tick=mission.grip_started+FD_GRIP_WAIT_MS-40U;
    fd_test_pose(150,150,0); move(); stopped();
    assert(mission.grip_pending && mission.recovery==FD_RECOVERY_IDLE);
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,1);
    fd_item(&vision.upper,0,primary,mission.selected.x,mission.selected.y,0);
    fd_lower_cargo(cargo,count); move();
    assert(step==206 && mission.loaded && mission.grip_count==count);
    assert(mission.zone_kind==hui_ku_zone(primary==VISION_ORANGE).kind);
    key_press(key4_Pin);
    if (primary==VISION_BLACK && !first && !delivered && mate==VISION_NONE) fd_wire_log("SWING_RECEIVE_BLACK");
    puts("PASS: legal post-swing cargo closes, confirms on a fresh post-grip frame and returns to its bay");
}

static void fd_chase_drive_log(void)
{
    ChaseDriveLog row;
    uint32_t first;
    const uint8_t *record;

    fd_fixture();
    first=hui_log.seq;
    faraway_chase_drive_observe();
    assert(hui_log.seq==first); /* No drive samples in initialization. */

    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
    Motor_SetDriveEnabled(1);
    body_move(50,0,-75.5f);
    motor_process();
    encoder1.speed=40810;
    encoder2.speed=-20405;
    encoder3.speed=encoder4.speed=0;
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,672);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,840);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,1680);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,3360);
    first=hui_log.seq;
    faraway_chase_drive_observe();
    assert(hui_log.seq==first+1);
    record=hui_record_at(hui_find_record(first));
    assert(record[8]==FIRST_LOG_CHASE_DRIVE && record[9]==32);
    memcpy(&row,record+HUI_LOG_HEADER,sizeof(row));
    assert(row.stage==203 && row.drive==1 && row.target_forward==500 && row.target_turn==-75.5f);
    assert(row.wheel_target[0]>0 && row.wheel_target[1]>0);
    assert(row.wheel_measured[0]==188 && row.wheel_measured[1]==-94);
    assert(row.pwm[0]==80 && row.pwm[1]==100 && row.pwm[2]==200 && row.pwm[3]==400);

    tick+=499;
    faraway_chase_drive_observe();
    assert(hui_log.seq==first+1);
    ++tick;
    Motor_SetDriveEnabled(0);
    faraway_chase_drive_observe();
    assert(hui_log.seq==first+2);
    record=hui_record_at(hui_find_record(first+1));
    memcpy(&row,record+HUI_LOG_HEADER,sizeof(row));
    assert(row.stage==203 && !row.drive && row.target_forward==0 && row.pwm[0]==0 &&
           row.wheel_target[0]==0 && row.wheel_measured[0]==188);

    mission.now=tick;
    fd_state(FD_APPROACH,FD_BEGIN);
    first=hui_log.seq;
    faraway_chase_drive_observe();
    assert(hui_log.seq==first);
    mission.trip=2;
    mission.target_kind=VISION_ORANGE;
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
    Motor_SetDriveEnabled(1);
    body_move(50,0,25);
    motor_process();
    faraway_chase_drive_observe();
    key_press(key4_Pin);
    fd_wire_log("CHASE_DRIVE");
    puts("PASS: KEY3 103/203 drive snapshots include signed encoder speeds, applied speed targets and timer PWM at 500 ms cadence");
}

static void fd_recorded_scene(void)
{
    uint32_t start;
    fd_fixture();
    field_map.track_count=2;
    field_tracks[0]=(FieldTrack){.id=42,.x=123,.y=168,.kind=VISION_GREEN,.visible=1};
    field_tracks[1]=(FieldTrack){.id=71,.x=107,.y=183,.kind=VISION_BLACK,.visible=1};
    fd_test_pose(150,145,0);
    fd_camera(&vision.upper,1);
    vision.upper.objects[0]=(VisionObject){.kind=VISION_ORANGE};
    field_map.aligned=field_map.count=1;
    field_map.frame=vision.upper.frame_id;
    field_map.points[0]=(FieldPoint){156,178,4,0,1};
    field_material_map=(FieldMaterialMap){.count=1,.observed=1,.frame=field_map.frame,.captured_ms=tick};
    field_material_map.points[0]=(FieldMaterial){156,178,VISION_ORANGE,0,0};
    start=tick;
    record_replay_motion(tick,false); record_replay_scene(tick);
    field_map.track_count=1;
    field_tracks[0].x=124;
    tick+=250; fd_test_pose(153,152,20);
    fd_camera(&vision.upper,0);
    field_material_map.count=0;
    record_replay_motion(tick,false); record_replay_scene(tick);
    assert(tick-start>=250U && hui_log.dropped==0);
    key_press(key4_Pin);
    fd_wire_log("REPLAY_SCENE");
    puts("PASS: map snapshot, track move/delete, upper overlay and two measured poses");
}

static void fd_log_window_request(uint32_t start)
{
    char query[96];
    snprintf(query,sizeof(query),"KREADW,%lu,%lu,%lu\n",(unsigned long)hui_log.boot,
             (unsigned long)hui_log.session,(unsigned long)start);
    command(query);
}

static void fd_stream_window(void)
{
    WireFrame frame;
    unsigned offset=0,chunks=0,bytes=0;
    uint32_t cursor=0,first_end=0,started;
    char ack[96];
    fd_fixture();
    hui_log.boot=14421;
    for (unsigned i=0;i<90U;++i) fd_record(FIRST_LOG_CHANGE,mission.stage);
    reset_wire();
    started=tick;
    fd_log_window_request(0);
    while (hui_log.read_pending) {
        faraway_report();
        tick+=5U;
        faraway_report();
        drain();
    }
    while (wire_next(wire,wire_size,&offset,&frame)) {
        if (frame.type!=U5_KEY2_CHUNK) continue;
        assert(wire_u32(frame.payload+8)==cursor);
        cursor=wire_u32(frame.payload+12);
        if (++chunks==1U) first_end=cursor;
        assert(!!(frame.payload[16]&HUI_CHUNK_MORE)==(chunks<HUI_WINDOW_FRAMES));
        bytes+=frame.length+12U;
    }
    assert(chunks==HUI_WINDOW_FRAMES && cursor>first_end && cursor<hui_log.seq);
    const unsigned simulated_rate=bytes*1000U/(tick-started);
    assert(simulated_rate>=12000U);
    assert(!hui_log.saved_seq && !hui_log.head);

    /* A receiver that missed the second frame can only acknowledge the first. */
    snprintf(ack,sizeof(ack),"KACK,%lu,%lu,%lu\n",(unsigned long)hui_log.boot,
             (unsigned long)hui_log.session,(unsigned long)first_end);
    command(ack);
    assert(hui_log.saved_seq==first_end && hui_log.records==hui_log.seq-first_end);
    key_press(key4_Pin);
    cursor=first_end;
    while (cursor<hui_log.seq) {
        const uint32_t previous=cursor;
        reset_wire(); offset=0;
        fd_log_window_request(cursor);
        while (hui_log.read_pending) { faraway_report(); drain(); tick+=5U; }
        while (wire_next(wire,wire_size,&offset,&frame)) {
            if (frame.type!=U5_KEY2_CHUNK) continue;
            assert(wire_u32(frame.payload+8)==cursor);
            cursor=wire_u32(frame.payload+12);
            if (cursor==hui_log.seq) assert(!(frame.payload[16]&HUI_CHUNK_MORE));
        }
        assert(cursor>previous);
    }
    assert(hui_log.saved_seq==first_end && hui_log.sealed);
    printf("PASS: UART5 window simulates %u B/s, retransmits a missed range, and retains unacknowledged records\n",
           simulated_rate);
}

static void fd_stream_reclaim(void)
{
    uint32_t start,next_event,next_read,next_save,cursor=0,lost=0,max_backlog=0;
    const uint32_t boot=14420;
    char request[96];
    WireFrame frame;
    fd_fixture();
    hui_log.boot=boot;
    reset_wire();
    start=next_event=next_read=next_save=tick;
    snprintf(request,sizeof(request),"KACK,%lu,%lu,1\n",
             (unsigned long)boot,(unsigned long)hui_log.session);
    command(request);
    assert(!hui_log.head && !hui_log.saved_seq); /* Cursor never sent so far. */
    while (tick-start<190000U) {
        unsigned offset=0;
        if (hui_log.active && tick-start>=180000U) key_press(key4_Pin);
        if (hui_log.active && (int32_t)(tick-next_event)>=0) {
            mission.now=tick;
            fd_record(FIRST_LOG_CHANGE,mission.stage);
            next_event+=100U;
        }
        if (cursor>hui_log.saved_seq && (int32_t)(tick-next_save)>=0) {
            snprintf(request,sizeof(request),"KACK,%lu,%lu,%lu\n",
                     (unsigned long)boot,(unsigned long)hui_log.session,(unsigned long)cursor);
            command(request);
            next_save=tick+450U;
        }
        if (!hui_log.active && hui_log.saved_seq==hui_log.seq) break;
        if (!hui_log.read_pending && cursor<hui_log.seq && (int32_t)(tick-next_read)>=0) {
            snprintf(request,sizeof(request),"KREAD,%lu,%lu,%lu\n",
                     (unsigned long)boot,(unsigned long)hui_log.session,(unsigned long)cursor);
            command(request);
            next_read=tick+100U;
        }
        faraway_report(); drain();
        while (wire_next(wire,wire_size,&offset,&frame)) {
            unsigned i,pos=HUI_CHUNK_HEADER;
            assert(frame.type!=U5_LIVE);
            if (frame.type==U5_KEY2_META) {
                assert(frame.length==32U && wire_u32(frame.payload+28)==hui_log.saved_seq);
            }
            if (frame.type!=U5_KEY2_CHUNK) continue;
            assert(wire_u32(frame.payload+8)==cursor);
            if (!lost && cursor>=12U) { lost=1; continue; } /* No disk save or ACK for this packet. */
            for (i=0;i<frame.payload[16];++i) {
                assert(wire_u32(frame.payload+pos)==cursor++);
                pos+=HUI_LOG_HEADER+frame.payload[pos+9U];
            }
            assert(pos==frame.length && cursor==wire_u32(frame.payload+12));
        }
        wire_size=0;
        if (hui_log.used-hui_log.head>max_backlog) max_backlog=hui_log.used-hui_log.head;
        tick+=5U;
    }
    assert(lost && hui_log.sealed && !hui_log.dropped && cursor==hui_log.seq);
    assert(hui_log.saved_seq==hui_log.seq && hui_log.head==hui_log.used && !hui_log.records);
    assert(hui_log.used>HUI_LOG_BYTES && max_backlog<HUI_LOG_BYTES);
    printf("PASS: 180 s live stream, one lost chunk retried, %lu bytes and %lu records saved, max RAM backlog %lu bytes\n",
           (unsigned long)hui_log.used,(unsigned long)cursor,(unsigned long)max_backlog);
}

static void fd_pair_rules(void)
{
    const FdPoint differences[]={{10,0},{8,4},{10.1f,0},{9.8f,3},{8,4.1f}};
    FdChoice orange={.seconds=10,.probability=.90f,.kind=VISION_ORANGE,.value=15};
    FdChoice black={.seconds=10,.probability=.90f,.kind=VISION_BLACK,.value=10};
    float span,depth;
    unsigned i;
    fd_fixture();
    for (i=0;i<sizeof(differences)/sizeof(differences[0]);++i) {
        const FdPoint a={150,170},d=differences[i],b={a.x+d.x,a.y+d.y};
        const FdPoint middle=fd_midpoint(a,b),entry={middle.x,middle.y-30};
        assert(fd_pair_geometry(a,b,entry,&span,&depth)==(i<2));
    }
    assert(fabsf(fd_expected(orange)/10-1.35f)<.00001f);
    assert(fabsf(fd_expected(black)/10-.9f)<.00001f);
    black.partner.kind=VISION_GREEN;
    assert(fabsf(fd_expected(black)/10-1.17f)<.00001f);
    orange.blockers=1;
    assert(fabsf(fd_expected(orange)/10-1.0125f)<.00001f);
    orange.blockers=2;
    assert(fabsf(fd_expected(orange)/10-.759375f)<.00001f);
    black.partner.kind=VISION_NONE;
    orange.blockers=0; orange.seconds=20; orange.weight=fd_expected(orange)/orange.seconds;
    black.weight=fd_expected(black)/black.seconds;
    mission.now=mission.started+1000U;
    assert(fd_better(black,orange));
    mission.now=mission.started+FD_ROUND_MS-30000U;
    assert(fd_better(orange,black));
    fd_test_pose(150,150,0);
    fd_camera(&vision.upper,5);
    fd_scene_item(0,VISION_ORANGE,0,35);
    fd_scene_item(1,VISION_BLUE,0,15);
    fd_scene_item(2,VISION_GREEN,0,24);
    vision.upper.objects[3].kind=VISION_BLUE;
    fd_scene_item(4,VISION_ORANGE,0,30);
    field_material_map.count=field_material_map.first_current=0;
    fd_map_blue((FdPoint){150,165});
    mission.now=tick; fd_upper();
    assert(fd_pickup_blockers((FdPoint){150,150},(FdPoint){150,185},VISION_ORANGE,&vision.upper.objects[0],NULL)==2);
    vision.upper.objects[1].position_present=0;
    assert(fd_pickup_blockers((FdPoint){150,150},(FdPoint){150,185},VISION_ORANGE,NULL,NULL)==1);
    puts("PASS: inclusive pair geometry, expected points and endgame; only located live objects affect scoring");

    const FdPoint here={150,150},green={147,150+61.2f*outward()},lead={153,150+58.8f*outward()};
    const FdPoint obstacle={150,150+20*outward()};
    const FdPickupLeg mate={&vision.upper.objects[1],lead};
    mission.trip=2;
    fd_test_pose(here.x,here.y,yard_yaw());
    fd_camera(&vision.upper,3);
    fd_item(&vision.upper,0,VISION_GREEN,green.x,green.y,0);
    fd_item(&vision.upper,1,VISION_BLACK,lead.x,lead.y,0);
    fd_item(&vision.upper,2,VISION_BLACK,obstacle.x,obstacle.y,0);
    mission.now=tick; fd_upper();
    const FdChoice pair=fd_score_pickup(VISION_GREEN,green,2,here,here,0,0,
                                       &vision.upper.objects[0],NULL,&mate,1);
    assert(pair.kind==VISION_BLACK && pair.partner.kind==VISION_GREEN && pair.route==FD_DIRECT && !pair.blockers);
    vision.upper.objects[2].kind=VISION_GREEN;
    const FdChoice blocked=fd_score_pickup(VISION_GREEN,green,2,here,here,0,0,
                                          &vision.upper.objects[0],NULL,&mate,1);
    assert(blocked.kind==VISION_BLACK && blocked.route!=FD_DIRECT && blocked.blockers==1);
    puts("PASS: mixed pair routing and scoring use the leading material's kind");
}

static void fd_pair_reassociate(void)
{
    const FdPoint primary={161.4f,133.8f},last={156.37f,133.14f},replacement={157.3f,137.4f};
    const FdPoint too_deep={156.4f,130.2f};
    FdChoice score;
    unsigned i;
    fd_weighted_chase(VISION_GREEN,0,60);
    mission.selected=(FdPoint){160.19f,129.66f};
    mission.target_lock=(FdPickupTarget){mission.selected,12};
    mission.partner=(FdPartner){.target={last,32},.kind=VISION_BLACK,.visible=1};
    fd_test_pose(142.4f,95.1f,22.48f);
    fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,primary.x,primary.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.aligned=field_map.count=1;
    field_map.points[0]=(FieldPoint){primary.x,primary.y,0,42,1};
    move();
    assert(step==203 && mission.partner.kind==VISION_BLACK && mission.partner.target.track==32 &&
           mission.partner.missing_frames==1 && !mission.partner.visible);
    assert(fd_dist(mission.plan.next,fd_midpoint(primary,last))<.15f);
    score=fd_score_current(fd_live_target(),fd_car(),fd_car(),0,NULL);
    assert(score.kind==VISION_GREEN && score.partner.kind==VISION_BLACK);
    move(); /* Polling the same upper exposure does not consume the second vote. */
    assert(mission.partner.kind==VISION_BLACK && mission.partner.missing_frames==1);

    fd_test_pose(142.4f,95.1f,22.48f);
    fd_camera(&vision.upper,3); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,primary.x,primary.y,0);
    fd_item(&vision.upper,1,VISION_BLACK,too_deep.x,too_deep.y,0);
    fd_item(&vision.upper,2,VISION_BLACK,replacement.x,replacement.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.count=3;
    field_map.points[1]=(FieldPoint){too_deep.x,too_deep.y,0,37,1};
    field_map.points[2]=(FieldPoint){replacement.x,replacement.y,0,36,1};
    mission.now=tick;
    fd_upper();
    assert(fd_live_partner(&vision.upper.objects[0]).item==&vision.upper.objects[2]);
    /* Run the pursuit against the logged green and replacement black without
       adding the synthetic depth rejection point as a third blocker. */
    fd_test_pose(142.4f,95.1f,22.48f);
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_GREEN,primary.x,primary.y,0);
    fd_item(&vision.upper,1,VISION_BLACK,replacement.x,replacement.y,0);
    field_map.frame=vision.upper.frame_id;
    field_map.count=2;
    field_map.points[1]=field_map.points[2];
    move();
    assert(step==203 && mission.target_lock.track==42 && mission.partner.target.track==36 &&
           mission.partner.visible && !mission.partner.missing_frames);
    assert(fd_dist(mission.plan.next,fd_midpoint(primary,replacement))<.15f);

    for (i=0;i<2;++i) {
        fd_test_pose(142.4f,95.1f,22.48f);
        fd_camera(&vision.upper,1); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_GREEN,primary.x,primary.y,0);
        field_map.frame=vision.upper.frame_id;
        field_map.count=1;
        move();
        assert(step==203 && mission.partner.kind==(i?VISION_NONE:VISION_BLACK));
    }
    score=fd_score_current(fd_live_target(),fd_car(),fd_car(),0,NULL);
    assert(score.kind==VISION_GREEN && !score.partner.kind && fd_dist(mission.plan.next,primary)<.15f);
    key_press(key4_Pin);
    puts("PASS: 55 s pair reacquires nearby black ID 36, ignores invalid depth and duplicate frames, drops after two misses");
}

static void fd_pair_receives(VisionKind primary,VisionKind runner,uint8_t receive)
{
    const float dir=outward(),yaw=yard_yaw();
    const FdPoint a={146,150+52*dir},b={154,150+(primary==runner?52:54)*dir};
    const VisionKind received[]={receive==1?runner:primary,runner};
    const unsigned count=receive==2?2:1;
    const VisionKind actual=receive==2 && runner==VISION_BLACK?VISION_BLACK:received[0];
    const uint8_t swapped=receive==1 || (receive==2 && actual!=primary);
    unsigned i;
    fd_weighted_chase(primary,yaw,60);
    mission.now=tick; fd_state(FD_SELECT,FD_BEGIN);
    fd_test_pose(150,150,yaw);
    fd_camera(&vision.upper,VISION_MAX_OBJECTS);
    for (i=0;i<VISION_MAX_OBJECTS-2U;++i) vision.upper.objects[i].kind=VISION_BLUE_MATERIAL_ZONE;
    fd_item(&vision.upper,VISION_MAX_OBJECTS-2U,primary,a.x,a.y,0);
    fd_item(&vision.upper,VISION_MAX_OBJECTS-1U,runner,b.x,b.y,0);
    fd_camera(&vision.lower,0);
    move();
    assert(step==202 && mission.target_kind==primary && mission.partner.kind==runner);
    assert(fd_dist(mission.selected,a)<.25f && fd_dist(mission.partner.target.point,b)<.25f);
    move();
    assert(step==203 && mission.plan.kind==FD_NEXT_OBJECT && fabsf(mission.plan.next.x-150)<.25f);
    if (receive==3) {
        fd_test_pose(150,150+32*dir,yaw);
        fd_camera(&vision.upper,2);
        fd_item(&vision.upper,0,primary,a.x,a.y,0);
        fd_item(&vision.upper,1,runner,b.x,b.y,0);
        fd_camera(&vision.lower,0); move();
        assert(step==203 && mission.pickup_locked);
        fd_test_pose(150,150+34*dir,yaw);
        fd_camera(&vision.upper,0); fd_camera(&vision.lower,0); move();
        assert(step==203 && mission.reason==FD_ADVANCE_FORWARD &&
               body_motion.target_forward==50);
        fd_test_pose(150,150+42.05f*dir,yaw);
        fd_lower_cargo(received,count); move();
    } else {
        fd_test_pose(150,150+32*dir,yaw);
        fd_camera(&vision.upper,0);
        fd_lower_cargo(received,count);
        move();
    }
    assert(step==204);
    move(); stopped();
    assert(mission.grip_pending && mission.target_kind==actual);
    assert(servo_angle==(actual==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG));
    fd_wait_for_grip_recheck();
    field_material_map.count=field_material_map.first_current=2;
    field_material_map.points[0]=(FieldMaterial){a.x,a.y,primary,0,58};
    field_material_map.points[1]=(FieldMaterial){b.x,b.y,runner,0,59};
    mission.target_lock.track=swapped?59:58;
    mission.partner.target.track=swapped?58:59;
    fd_test_pose(fd_car().x,fd_car().y,yaw);
    fd_camera(&vision.upper,0); fd_lower_cargo(received,count); move();
    assert(step==206 && mission.loaded && mission.grip_count==count &&
           task_info.held_kind==actual && mission.zone_kind==hui_ku_zone(0).kind);
    assert(field_material_map.count==2-count);
    if (count==1) assert(field_material_map.points[0].track_id==(swapped?58U:59U));
    key_press(key4_Pin);
    if (primary==VISION_BLACK && runner==VISION_GREEN && receive==1) fd_wire_log("PAIR_PARTNER");
    puts("PASS: 24 target frame selects a pair and only deletes the received material");
}

static void fd_detour_entry_case(uint8_t use_b,uint8_t pass)
{
    const FdPoint goal=fd_weighted_chase(VISION_ORANGE,0,62),start={150,150},black={112,192};
    FdPoint via,block,here;
    unsigned i;
    mission.pickup_locked=1;
    fd_test_pose(start.x,start.y,0);
    fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
    fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
    fd_scene_item(1,VISION_BLUE,0,20);
    mission.now=tick; fd_upper(); first_delivery_observe_lower();
    if (use_b) {
        mission.encounter.action=FD_BYPASS;
        mission.encounter.via=(FdPoint){163,170};
        assert(fd_execute_bypass(&vision.upper.objects[0]));
    } else fd_chase((FdTarget){goal,&vision.upper.objects[0],52,0});
    assert(mission.detour_tried && Motor_DriveEnabled());
    via=mission.detour_end;
    assert(!fd_detour_arrived((FdTarget){goal,&vision.upper.objects[0],52,0}));
    block=fd_midpoint(via,goal);
    for (i=0;i<(pass?1U:2U);++i) {
        fd_test_pose(via.x,via.y,0);
        fd_camera(&vision.upper,pass?1:3); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
        if (!pass) {
            fd_item(&vision.upper,1,VISION_BLUE,block.x,block.y,0);
            fd_item(&vision.upper,2,VISION_BLACK,black.x,black.y,0);
        }
        move();
        if (!pass && !i) assert(step==203 && mission.reason==FD_ROUTE_RECHECK);
    }
    if (pass) {
        assert(step==203 && mission.target_kind==VISION_ORANGE && !mission.detour_tried);
    } else {
        assert(step==201 && !mission.pickup_locked && mission.reason==FD_ENTRY_FAILED);
        assert(fd_route_deferred(VISION_ORANGE,goal,77));
        here=fd_at(via,atan2f(goal.x-via.x,goal.y-via.y),0,5.1f);
        fd_test_pose(here.x,here.y,0);
        fd_camera(&vision.upper,3); fd_camera(&vision.lower,0);
        fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
        fd_item(&vision.upper,1,VISION_BLUE,block.x,block.y,0);
        fd_item(&vision.upper,2,VISION_BLACK,black.x,black.y,0);
        move();
        assert(step==202 && mission.target_kind==VISION_BLACK);
        assert(fd_route_deferred(VISION_ORANGE,goal,98));
        here=(FdPoint){via.x+(via.x>start.x?21:-21),via.y};
        for (i=0;i<2;++i) {
            fd_test_pose(here.x,here.y,0);
            fd_camera(&vision.upper,2); fd_camera(&vision.lower,0);
            fd_item(&vision.upper,0,VISION_ORANGE,goal.x,goal.y,0);
            fd_item(&vision.upper,1,VISION_BLUE,block.x,block.y,0);
            mission.now=tick; fd_upper(); fd_update_deferred_routes();
        }
        assert(!fd_route_deferred(VISION_ORANGE,goal,104));
    }
    if (use_b && !pass) {
        key_press(key4_Pin);
        fd_wire_log("PICKUP_ENTRY");
    }
    puts("PASS: arrived detour checks the actual entrance, preserves open pickup or defers blocked entry");
}

int main(int argc,char **argv)
{
    setvbuf(stdout,NULL,_IONBF,0);
    tick=2000; Motor_Init(); assert(faraway_init());
#define RUN(call) do { if (argc==1 || strcmp(argv[1],#call)==0) { puts("RUN " #call); call; } } while (0)
    RUN(fd_startup_sequence()); RUN(fd_startup_locks_pile()); RUN(fd_startup_blue_restarts());
    RUN(fd_first_green_reselects());RUN(fd_pickup_clears_green_memory());RUN(fd_two_at_pickup());
    RUN(fd_retry_after_pickup_loss(1));RUN(fd_retry_after_pickup_loss(2));
    RUN(fd_retry_rejoins_during_reverse(1));RUN(fd_retry_rejoins_during_reverse(2));
    RUN(fd_clear_blocked_pile(0)); RUN(fd_clear_blocked_pile(1));
    RUN(fd_lost_target_moves_forward(1,1));RUN(fd_lost_target_moves_forward(0,1));RUN(fd_lost_target_moves_forward(2,1));
    RUN(fd_lost_target_moves_forward(1,0));
    RUN(fd_weighted_chase_mouth(0));RUN(fd_weighted_chase_mouth(1));
    RUN(fd_crowded_vision());
    RUN(fd_recorded_scene());RUN(fd_stream_reclaim()); RUN(fd_stream_window());
    RUN(fd_retry_recheck(1));RUN(fd_retry_recheck(2));
    RUN(fd_grip_wait_requires_fresh_lower());
    RUN(fd_grip_recheck_empty());RUN(fd_abandon_rechecks_orange_in_roi());
    RUN(fd_colour_corridor());RUN(fd_chase_direct_and_detour());RUN(fd_approach_turn_and_wait());
    RUN(fd_chase_drive_log());
    RUN(fd_blocks_and_search());RUN(fd_search_ignores_blue_history());RUN(fd_chase_lost_target_timeout(1));RUN(fd_chase_lost_target_timeout(2));RUN(fd_upper_wait_diagnostics());RUN(fd_old_point());
    RUN(fd_trial_insert());RUN(fd_mixed_lower_view());
    RUN(fd_weighted_insert_exit(0)); RUN(fd_weighted_insert_exit(1));
    RUN(fd_wrong_mouth_reverses_30());RUN(fd_wrong_mouth_clears_in_15());
    RUN(fd_wrong_mouth_waits_for_lower());RUN(fd_wrong_mouth_key4());RUN(fd_multiple_mouth_keeps_retreating());
    RUN(fd_orange_only_grip(2));RUN(fd_orange_only_grip(VISION_MAX_OBJECTS));
    RUN(fd_orange_ambiguous_recheck(VISION_ORANGE));
    RUN(fd_orange_ambiguous_recheck(VISION_NONE));
    RUN(fd_orange_ambiguous_recheck(VISION_BLACK));
    RUN(fd_dock_fix_field_bounds()); RUN(fd_dock_handoff(0)); RUN(fd_dock_handoff(1));
    RUN(fd_trial_at_logged_pose());RUN(fd_return_detour_speed());RUN(fd_blue_pickup_clearance());RUN(fd_return_goal_margin());
    RUN(fd_return_from_logged_bay_pose());
    RUN(fd_push_latched_load());
    RUN(fd_return_recovery(VISION_GREEN,1));RUN(fd_return_recovery(VISION_ORANGE,0));
    RUN(fd_return_recovery(VISION_BLACK,1));RUN(fd_return_recovery(VISION_BLACK,0));
    RUN(fd_return_empty_window_boundaries());
    RUN(fd_drop_wait(1,0)); RUN(fd_drop_wait(1,1)); RUN(fd_drop_wait(2,0));
    RUN(fd_key4_during_recovery());
    RUN(fd_terminal_turn_at_bay_edge());
    RUN(fd_key4_all_stages());
    RUN(fd_pick_round_two(0));RUN(fd_pick_round_two(1));RUN(fd_later_trip_timeout());
    RUN(fd_second_weights());
    RUN(fd_block_send_test());
    RUN(fd_blue_mouth_swing(0,FD_CHASE)); RUN(fd_blue_mouth_swing(-1,FD_CHASE));
    RUN(fd_blue_mouth_swing(0,FD_TURN));
    RUN(fd_swing_picks_visible(1)); RUN(fd_swing_picks_visible(0));
    RUN(fd_block_clear_test(0)); RUN(fd_block_clear_test(1)); RUN(fd_swing_key4());
    RUN(fd_blocked_only_target()); RUN(fd_mouth_material_takes_over_orange());
    RUN(fd_field_target_frames()); RUN(fd_material_slots()); RUN(fd_all_options_rejected());
    RUN(fd_field_mouth_A(0)); RUN(fd_field_mouth_A(1)); RUN(fd_blue_right_bypass()); RUN(fd_dense_route_commit());
    RUN(fd_bypass_faces_selected_target());
    RUN(fd_locked_bypass_keeps_goal());
    RUN(fd_locked_target_reassociates());
    RUN(fd_bypass_mouth_priority(VISION_NONE,0)); RUN(fd_bypass_mouth_priority(VISION_NONE,1));
    RUN(fd_bypass_mouth_priority(VISION_BLUE,1)); RUN(fd_bypass_mouth_priority(VISION_ORANGE,1));
    RUN(fd_pair_rules()); RUN(fd_pair_reassociate()); RUN(fd_pair_receives(VISION_BLACK,VISION_GREEN,1));
    RUN(fd_pair_receives(VISION_GREEN,VISION_BLACK,1));
    RUN(fd_pair_receives(VISION_GREEN,VISION_BLACK,2)); RUN(fd_pair_receives(VISION_BLACK,VISION_GREEN,3));
    RUN(fd_pair_receives(VISION_GREEN,VISION_GREEN,0)); RUN(fd_pair_receives(VISION_BLACK,VISION_BLACK,2));
    RUN(fd_detour_entry_case(0,1)); RUN(fd_detour_entry_case(0,0));
    RUN(fd_detour_entry_case(1,1)); RUN(fd_detour_entry_case(1,0));
    RUN(fd_blocked_redirect_confirmation(0)); RUN(fd_blocked_redirect_confirmation(1));
    RUN(fd_trip_switch_limit());
    RUN(fd_lost_old_target_at_switch_limit(1)); RUN(fd_lost_old_target_at_switch_limit(0));
    RUN(fd_load_at_switch_limit(FD_CHASE,0)); RUN(fd_load_at_switch_limit(FD_CHASE,1));
    RUN(fd_load_at_switch_limit(FD_SEARCH,0)); RUN(fd_load_at_switch_limit(FD_SELECT,0));
    RUN(fd_load_at_switch_limit(FD_RECOVER,0));
    RUN(fd_approach_route_timeout(0)); RUN(fd_approach_route_timeout(1));
    RUN(fd_chase_route_timeout(0)); RUN(fd_chase_route_timeout(1));
    RUN(fd_map_target_does_not_block_itself()); RUN(fd_no_route_moved_blocker()); RUN(fd_blocked_chase_defers_entry());
    RUN(fd_legal_material_load(VISION_GREEN,2,0)); RUN(fd_legal_material_load(VISION_GREEN,2,1));
    RUN(fd_legal_material_load(VISION_BLACK,2,1)); RUN(fd_legal_material_load(VISION_BLACK,3,1));
    RUN(fd_black_recheck_delivers_actual(VISION_GREEN,1));
    RUN(fd_black_recheck_delivers_actual(VISION_GREEN,2));
    RUN(fd_black_recheck_delivers_actual(VISION_ORANGE,1));
    RUN(fd_black_recheck_failure(VISION_NONE)); RUN(fd_black_recheck_failure(VISION_BLUE));
    RUN(fd_black_return_reacts_to_blue());
    RUN(fd_black_requires_fresh_lower_proof());
    RUN(fd_illegal_cargo(0)); RUN(fd_illegal_cargo(1)); RUN(fd_illegal_cargo(2)); RUN(fd_illegal_cargo(3));
    RUN(fd_reverse_replay(VISION_BLUE)); RUN(fd_reverse_replay(VISION_GREEN));
    RUN(fd_clear_jam_swing(0)); RUN(fd_clear_jam_swing(1)); RUN(fd_clear_jam_swing(2)); RUN(fd_clear_jam_swing(3));
    RUN(fd_swing_receive(VISION_BLACK,VISION_NONE,0,0)); RUN(fd_swing_receive(VISION_BLACK,VISION_GREEN,0,0));
    RUN(fd_swing_receive(VISION_ORANGE,VISION_NONE,0,0)); RUN(fd_swing_receive(VISION_GREEN,VISION_NONE,1,0));
    RUN(fd_swing_receive(VISION_BLACK,VISION_NONE,1,0)); RUN(fd_swing_receive(VISION_BLACK,VISION_NONE,1,1));
    printf("PASS: KEY3 team=%d host suite\n",RETURN_TEAM);
    return 0;
}

