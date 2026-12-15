/*
 * AI VALIDATION ONLY: production sensor JSON routes with fake UART/snapshots.
 * Compare the returned FK with shared FK and exercise invalid/stale inputs.
 * Check that read requests preserve locomotion and emit no movement command.
 */
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "servo_feedback.h"
#include "imu.h"

static int feedback_reads, imu_reads;
void servo_feedback_get_snapshot(JointFeedbackSnapshot *out) { *out=feedback;feedback_reads++; }
void imu_get_snapshot(ImuSnapshot *out) { *out=imu;imu_reads++; }
static cJSON *item(cJSON *o,const char *name) { cJSON *v=cJSON_GetObjectItemCaseSensitive(o,name);CHECK(v);return v; }
static void text_is(cJSON *o,const char *name,const char *value)
{ CHECK(cJSON_IsString(item(o,name)));CHECK(strcmp(item(o,name)->valuestring,value)==0); }
static cJSON *read(int id,const char *module,const char *command,const char *params="{}")
{
    cJSON *r=exchange(wire(id,module,command,params),id);
    CHECK(cJSON_IsTrue(item(r,"accepted")));text_is(r,"module",module);text_is(r,"code","COMM_OK");
    CHECK(item(r,"id")->valuedouble==id);return r;
}
static void sized(cJSON *r)
{ char line[COMMUNICATION_TX_CAPACITY];CHECK(cJSON_PrintPreallocated(r,line,sizeof(line)-1,0)); }
static void expect(const std::string &text,const char *code,int accepted)
{ expect(text.c_str(),code,accepted); }

int main(void)
{
    setup();communication_initialize(115200);request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    const char *names[]={"FL","FR","RL","RR"};
    const char *joints[]={"hip_roll","hip_pitch","knee_pitch"};
    cJSON *r=read(100,"system","get_info");
    cJSON *info=item(r,"info"),*services=item(info,"read_services");
    CHECK(cJSON_GetArraySize(services)==5);
    const char *expected[]={"feedback/get_snapshot","imu/get_snapshot","kinematics/get_foot_positions","odometry/get_snapshot","luna/get_snapshot"};
    for (int i=0;i<5;i++) CHECK(strcmp(cJSON_GetArrayItem(services,i)->valuestring,expected[i])==0);
    CHECK(item(item(info,"trot_settings"),"forward_m_s")->valuedouble==config.trot.forward_m_s);
    CHECK(item(item(info,"trot_settings"),"yaw_rad_s")->valuedouble==config.trot.yaw_rad_s);
    sized(r);cJSON_Delete(r);
    r=read(101,"feedback","get_snapshot");cJSON *data=item(r,"data");
    CHECK(feedback_reads==1 && imu_reads==0);text_is(data,"frame","mathematical_joint");
    cJSON *all=item(data,"joint");CHECK(cJSON_GetArraySize(all)==4);
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) {
        cJSON *m=item(item(all,names[l]),joints[j]);text_is(m,"quality","VALID");
        CHECK(fabs(item(m,"value_rad")->valuedouble-feedback.joint[l][j].value_rad)<1e-12);
        CHECK(item(m,"age_us")->valuedouble==item(data,"timestamp_us")->valuedouble-item(m,"sampled_at_us")->valuedouble);
    }
    sized(r);cJSON_Delete(r);
    imu.roll={0.1,MEASUREMENT_VALID,now_us};imu.pitch={-0.2,MEASUREMENT_VALID,now_us};
    imu.yaw={0.3,MEASUREMENT_VALID,now_us};imu.reference_epoch=7;imu.orientation_accuracy=3;
    imu.gyro.quality=MEASUREMENT_VALID;imu.gyro.sampled_at_us=now_us;
    imu.gyro.xyz_rad_s[0]=0.4;imu.gyro.xyz_rad_s[1]=-0.5;imu.gyro.xyz_rad_s[2]=0.6;
    r=read(102,"imu","get_snapshot");data=item(r,"data");CHECK(imu_reads==1);
    text_is(data,"frame","B");CHECK(item(data,"reference_epoch")->valuedouble==7);
    CHECK(item(item(data,"roll"),"value_rad")->valuedouble==0.1);
    CHECK(cJSON_GetArrayItem(item(item(data,"gyro"),"xyz_rad_s"),1)->valuedouble==-0.5);
    sized(r);cJSON_Delete(r);
    fresh();r=read(103,"kinematics","get_foot_positions","{\"max_age_us\":250000}");data=item(r,"data");
    text_is(data,"frame","B");text_is(data,"point","foot_ball_center");
    all=item(data,"feet");CHECK(cJSON_GetArraySize(all)==4);
    for(int l=0;l<4;l++) {
        double q[3],p[3];for(int j=0;j<3;j++) q[j]=feedback.joint[l][j].value_rad;
        CHECK(leg_foot_position(&ROBOT_GEOMETRY.leg[l],q,p));
        cJSON *foot=item(all,names[l]);CHECK(cJSON_IsTrue(item(foot,"valid")));text_is(foot,"code","FK_OK");
        const char *axes[]={"x","y","z"};
        for(int a=0;a<3;a++) CHECK(fabs(item(item(foot,"position_m"),axes[a])->valuedouble-p[a])<1e-12);
    }
    sized(r);cJSON_Delete(r);
    fresh();feedback.joint[0][0].quality=MEASUREMENT_READ_ERROR;
    feedback.joint[1][1].sampled_at_us=1;
    feedback.joint[2][2].sampled_at_us=now_us+1000000;
    r=read(104,"kinematics","get_foot_positions","{\"max_age_us\":250000}");all=item(item(r,"data"),"feet");
    const char *errors[]={"FK_FEEDBACK_INVALID","FK_FEEDBACK_STALE","FK_FEEDBACK_TIME_INVALID"};
    for(int l=0;l<3;l++) { text_is(item(all,names[l]),"code",errors[l]);CHECK(cJSON_IsNull(item(item(all,names[l]),"position_m"))); }
    CHECK(cJSON_IsTrue(item(item(all,"RR"),"valid")));cJSON_Delete(r);
    r=read(105,"kinematics","get_foot_positions","{\"leg\":\"RR\",\"max_age_us\":250000}");
    CHECK(cJSON_GetArraySize(item(item(r,"data"),"feet"))==1);cJSON_Delete(r);
    feedback.joint[0][0].quality=MEASUREMENT_VALID;feedback.joint[0][0].value_rad=NAN;
    imu.roll.value_rad=NAN;imu.gyro.xyz_rad_s[0]=INFINITY;
    r=read(106,"feedback","get_snapshot");cJSON *m=item(item(item(item(r,"data"),"joint"),"FL"),"hip_roll");
    text_is(m,"quality","INVALID_VALUE");CHECK(cJSON_IsNull(item(m,"value_rad")));cJSON_Delete(r);
    r=read(107,"imu","get_snapshot");data=item(r,"data");
    text_is(item(data,"roll"),"quality","INVALID_VALUE");text_is(item(data,"gyro"),"quality","INVALID_VALUE");cJSON_Delete(r);
    expect(wire(108,"feedback","get_snapshot","{\"leg\":\"FL\"}"),"COMM_BAD_PARAMS",0);
    expect(wire(109,"imu","reset"),"COMM_UNKNOWN_COMMAND",0);
    expect(wire(110,"kinematics","get_foot_positions"),"COMM_BAD_PARAMS",0);
    expect(wire(111,"kinematics","get_foot_positions","{\"max_age_us\":0}"),"COMM_BAD_PARAMS",0);
    expect(wire(112,"kinematics","get_foot_positions","{\"max_age_us\":1.5}"),"COMM_BAD_PARAMS",0);
    expect(wire(113,"kinematics","get_foot_positions","{\"max_age_us\":250000,\"leg\":\"XX\"}"),"COMM_BAD_PARAMS",0);
    expect(wire(114,"kinematics","get_foot_positions","{\"max_age_us\":250000,\"other\":1}"),"COMM_BAD_PARAMS",0);
    expect(wire(115,"unknown","get_snapshot"),"COMM_UNKNOWN_MODULE",0);
    expect(wire(116,"luna","unknown"),"COMM_UNKNOWN_COMMAND",0);
    CHECK(state().state==STATE_DISABLED && instructions==0 && instruction.action==OUTPUT_NO_CHANGE);
    printf("AI sensor protocol: %d checks passed; no physical hardware used.\n",checks);
    return 0;
}
