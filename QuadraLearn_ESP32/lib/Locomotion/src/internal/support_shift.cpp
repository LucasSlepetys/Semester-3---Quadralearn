/*
 * Shared planar support geometry for trials and later crawl planning.
 * CoM projection and inward edge distances use the actual planned foot bottoms.
 * The nearest point in the inset triangle is a candidate, not an IK or balance pass.
 */
#include "support_shift.h"
#include <math.h>
#include <string.h>

static const double EPS = 1e-9;
typedef struct { double p[2]; } Point;
typedef struct { double n[4][2], a[4]; int count; } Polygon;

static double cross(const Point *a, const Point *b, const Point *c)
{
    double x=b->p[0]-a->p[0], y=b->p[1]-a->p[1];
    double u=c->p[0]-a->p[0], v=c->p[1]-a->p[1];
    return x*v-y*u;
}
//A small convex hull also handles a nonrectangular four-foot stance.
static LocoCode polygon(const double feet[LEG_COUNT][3], unsigned mask, Polygon *out)
{
    Point p[4], hull[8]; int count=0;
    if (!feet || !out || (mask&~15u)) return LOCO_INVALID_ARGUMENT;
    for (int l=0;l<LEG_COUNT;l++) if (mask&(1u<<l)) {
        for (int k=0;k<3;k++) if (!isfinite(feet[l][k])) return LOCO_INVALID_ARGUMENT;
        if (fabs(feet[l][2])>1e-6) return LOCO_SUPPORT_GEOMETRY;
        p[count++]={{feet[l][0],feet[l][1]}};
    }
    if (count<3) return LOCO_SUPPORT_GEOMETRY;
    for (int i=0;i<count;i++) for (int j=i+1;j<count;j++)
        if (p[j].p[0]<p[i].p[0] || (p[j].p[0]==p[i].p[0] && p[j].p[1]<p[i].p[1])) {
            Point tmp=p[i];p[i]=p[j];p[j]=tmp;
        }
    int n=0;
    for (int i=0;i<count;i++) {
        while (n>=2 && cross(&hull[n-2],&hull[n-1],&p[i])<=1e-12) n--;
        hull[n++]=p[i];
    }
    int lower=n;
    for (int i=count-2;i>=0;i--) {
        while (n>lower && cross(&hull[n-2],&hull[n-1],&p[i])<=1e-12) n--;
        hull[n++]=p[i];
    }
    n--;
    if (n<3) return LOCO_SUPPORT_GEOMETRY;
    out->count=n;
    for (int i=0;i<n;i++) {
        int j=(i+1)%n;
        double x=hull[j].p[0]-hull[i].p[0], y=hull[j].p[1]-hull[i].p[1];
        double d=hypot(x,y);
        if (d<EPS) return LOCO_SUPPORT_GEOMETRY;
        out->n[i][0]=-y/d;out->n[i][1]=x/d;
        out->a[i]=out->n[i][0]*hull[i].p[0]+out->n[i][1]*hull[i].p[1];
    }
    return LOCO_OK;
}
static double margin(const Polygon *p, const double g[2])
{
    double m=INFINITY;
    for (int i=0;i<p->count;i++) {
        const double *n=p->n[i];double a=p->a[i];
        double d=n[0]*g[0]+n[1]*g[1]-a;
        m=fmin(m,d);
    }
    return m;
}
LocoCode support_margin(const double feet[LEG_COUNT][3], unsigned mask,
    const double com[3], double *out)
{
    if (!com || !out || !isfinite(com[0]) || !isfinite(com[1]) || !isfinite(com[2])) return LOCO_INVALID_ARGUMENT;
    Polygon p;LocoCode r=polygon(feet,mask,&p);
    if (r==LOCO_OK) *out=margin(&p,com);
    return r;
}
LocoCode support_com(const LocomotionConfig *config, const double body[3],
    const double rotation[3][3], double out[3])
{
    if (!config || !config->geometry || !config->geometry->mass.com_available || !body || !rotation || !out)
        return LOCO_INVALID_CONFIGURATION;
    const double *g_B=config->geometry->mass.com_B_m, *b_W=body;
    const double (*R_WB)[3]=rotation;
    double g_W[3];
    for (int i=0;i<3;i++) {
        g_W[i]=b_W[i];
        for (int k=0;k<3;k++) g_W[i]+=R_WB[i][k]*g_B[k];
        if (!isfinite(g_W[i])) return LOCO_INVALID_CONFIGURATION;
    }
    memcpy(out,g_W,sizeof(g_W));return LOCO_OK;
}
static void consider(const Polygon *p, double inset, const double original[2],
    const double point[2], double *best_distance, double best[2])
{
    if (margin(p,point)<inset-EPS) return;
    double x=point[0]-original[0], y=point[1]-original[1], d=x*x+y*y;
    if (d<*best_distance) { *best_distance=d;best[0]=point[0];best[1]=point[1]; }
}
LocoCode support_shift_plan(const LocomotionConfig *config, const SupportShiftInput *in,
    double maximum_shift_m, SupportShiftPlan *out)
{
    if (!in || !out || in->lifted_leg<LEG_FL || in->lifted_leg>LEG_RR
        || !isfinite(in->margin_m) || in->margin_m<0 || !isfinite(in->trim_forward_m)
        || !isfinite(in->trim_left_m) || !isfinite(maximum_shift_m) || maximum_shift_m<=0)
        return LOCO_INVALID_ARGUMENT;
    Polygon p;LocoCode r=polygon(in->foot_bottom_W_m,15u^(1u<<in->lifted_leg),&p);
    if (r!=LOCO_OK) return r;
    double g[3];r=support_com(config,in->body_origin_W_m,in->body_to_world_rotation,g);
    if (r!=LOCO_OK) return r;
    double m=in->margin_m,best[2]={},distance=INFINITY;
    consider(&p,m,g,g,&distance,best);
    for (int i=0;i<p.count;i++) {
        const double *n=p.n[i];double a=p.a[i]+m;
        double d=a-n[0]*g[0]-n[1]*g[1];
        double candidate[2]={g[0]+d*n[0],g[1]+d*n[1]};
        consider(&p,m,g,candidate,&distance,best);
        for (int j=i+1;j<p.count;j++) {
            const double *v=p.n[j];double b=p.a[j]+m;
            double det=n[0]*v[1]-n[1]*v[0];
            if (fabs(det)<EPS) continue;
            candidate[0]=(a*v[1]-n[1]*b)/det;
            candidate[1]=(n[0]*b-a*v[0])/det;
            consider(&p,m,g,candidate,&distance,best);
        }
    }
    if (!isfinite(distance)) return LOCO_SUPPORT_MARGIN;
    SupportShiftPlan plan={};
    double psi=atan2(in->body_to_world_rotation[1][0],in->body_to_world_rotation[0][0]);
    double x=in->trim_forward_m,y=in->trim_left_m;
    double t[2]={cos(psi)*x-sin(psi)*y,sin(psi)*x+cos(psi)*y};
    for (int k=0;k<2;k++) {
        plan.automatic_shift_W_m[k]=best[k]-g[k];
        plan.applied_shift_W_m[k]=plan.automatic_shift_W_m[k]+t[k];
        plan.body_target_W_m[k]=in->body_origin_W_m[k]+plan.applied_shift_W_m[k];
        best[k]+=t[k];
    }
    plan.body_target_W_m[2]=in->body_origin_W_m[2];
    if (hypot(plan.applied_shift_W_m[0],plan.applied_shift_W_m[1])>maximum_shift_m+EPS)
        return LOCO_SHIFT_LIMIT;
    plan.predicted_margin_m=margin(&p,best);
    if (plan.predicted_margin_m<m-EPS) return LOCO_SUPPORT_MARGIN;
    int index=0;
    for (int l=0;l<LEG_COUNT;l++) if (l!=in->lifted_leg) plan.supporting_legs[index++]=(LegId)l;
    *out=plan;return LOCO_OK;
}
