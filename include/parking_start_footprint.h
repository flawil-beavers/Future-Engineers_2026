#pragma once

#include <math.h>
#include "config.h"

// Physical chassis, centre protrusions and four wheels, in the same rear-axle
// frame as simulation/parking_exit_swept_search.py. This intentionally avoids
// the empty corners of a single bounding box next to the pink parking pieces.
namespace parking_start_footprint {
struct Point { float x, y; };
struct Quad { Point p[4]; };

constexpr float CHASSIS_HALF_WIDTH_MM = 50.0f;
constexpr float RAIL_FACE_RESERVE_MM = 5.0f;

// Half of the convex hull of robotQuads at zero yaw with both full steering
// locks and its default racing dimensions. A linear projection reaches its
// extrema at hull vertices. The other half has mirrored Y coordinates.
constexpr Point RACING_PASS_HALF_HULL[] = {
    {-40.0f,25.0f}, {-35.0f,50.0f}, {-21.6f,62.5f},
    {98.905716f,74.932159f}, {121.071914f,63.371031f},
    {124.743404f,46.748236f}, {125.0f,25.0f}
};

struct PassingExtents { float minForward, minSide, maxSide; };

inline PassingExtents racingPassingExtents(float cosine, float sine)
{
    PassingExtents result{INFINITY,INFINITY,-INFINITY};
    const float absCosine=fabsf(cosine),absSine=fabsf(sine);
    for (const Point &p:RACING_PASS_HALF_HULL)
    {
        const float forward=p.x*cosine, side=p.x*sine;
        const float forwardHalf=p.y*absSine, sideHalf=p.y*absCosine;
        result.minForward=fminf(result.minForward,forward-forwardHalf);
        result.minSide=fminf(result.minSide,side-sideHalf);
        result.maxSide=fmaxf(result.maxSide,side+sideHalf);
    }
    return result;
}

constexpr float straightHalfWidth(float outsideWidth)
{
    return outsideWidth*0.5f > CHASSIS_HALF_WIDTH_MM
        ? outsideWidth*0.5f : CHASSIS_HALF_WIDTH_MM;
}

inline Quad rectangle(float x, float y, float hx, float hy, float angle) {
    Quad q{};
    const float c = cosf(angle), s = sinf(angle);
    const float sx[4] = {1, 1, -1, -1}, sy[4] = {1, -1, -1, 1};
    for (int i = 0; i < 4; ++i)
        q.p[i] = {x + c*sx[i]*hx - s*sy[i]*hy,
                  y + s*sx[i]*hx + c*sy[i]*hy};
    return q;
}
inline bool overlaps(const Quad &a, const Quad &b) {
    for (int side = 0; side < 2; ++side) {
        const Quad &q = side ? b : a;
        for (int i = 0; i < 4; ++i) {
            const Point axis = {q.p[i].y-q.p[(i+1)%4].y,
                                q.p[(i+1)%4].x-q.p[i].x};
            float amin=INFINITY, amax=-INFINITY, bmin=INFINITY, bmax=-INFINITY;
            for (int j=0; j<4; ++j) {
                const float av=a.p[j].x*axis.x+a.p[j].y*axis.y;
                const float bv=b.p[j].x*axis.x+b.p[j].y*axis.y;
                amin=fminf(amin,av); amax=fmaxf(amax,av);
                bmin=fminf(bmin,bv); bmax=fmaxf(bmax,bv);
            }
            if (amax < bmin || bmax < amin) return false;
        }
    }
    return true;
}

// Shared physical polygons for parking checks and passing-side verification.
// wheelSign uses firmware steering sign; +/-1 checks both steering extremes.
inline void robotQuads(float x, float y, float headingDeg, int wheelSign,
                       float bodyMargin, Quad (&bodies)[6], float outsideWidth=125.0f,
                       float rearOverhang=40.0f, float frontAxle=100.0f,
                       float frontTip=125.0f, float steeredFrontTip=0.0f,
                       float measuredLeft=NAN, float measuredRight=NAN) {
    constexpr float rad=0.017453292519943295f;
    const float h=headingDeg*rad, c=cosf(h), s=sinf(h);
    const float left=isfinite(measuredLeft) ? measuredLeft :
        (wheelSign<0 ? -37.545f : (wheelSign>0 ? 62.455f : 0));
    const float right=isfinite(measuredRight) ? measuredRight :
        (wheelSign<0 ? -62.455f : (wheelSign>0 ? 37.545f : 0));
    const float wheelY=0.5f*outsideWidth-12.5f;
    // Preserve the front/side outlines; only trim rear body extensions to
    //the measured rear overhang. Defaults retain the established exit model.
    const float wideRear=fminf(35.0f,rearOverhang);
    const Quad local[6] = {
        rectangle((110.0f-wideRear)*0.5f,0,(110.0f+wideRear)*0.5f+bodyMargin,
                  CHASSIS_HALF_WIDTH_MM+bodyMargin,0),
        rectangle((frontTip-rearOverhang)*0.5f,0,(frontTip+rearOverhang)*0.5f+bodyMargin,25+bodyMargin,0),
        rectangle(0,wheelY,21.6f+bodyMargin,12.5f+bodyMargin,0),
        rectangle(0,-wheelY,21.6f+bodyMargin,12.5f+bodyMargin,0),
        rectangle(frontAxle,wheelY,21.6f+bodyMargin,12.5f+bodyMargin,left*rad),
        rectangle(frontAxle,-wheelY,21.6f+bodyMargin,12.5f+bodyMargin,right*rad)
    };
    for (int i=0;i<6;++i) {
        bodies[i]=local[i];
        if (i>=4 && wheelSign && steeredFrontTip>0.0f) {
            // Parking-only measured steering overhang. Enclose both the
            // original rotated tyre and its additional forward reach; do
            // not translate it and silently remove its rear swept area.
            float minX=INFINITY,maxX=-INFINITY,minY=INFINITY,maxY=-INFINITY;
            for (const Point &p:bodies[i].p) {
                minX=fminf(minX,p.x);maxX=fmaxf(maxX,p.x);
                minY=fminf(minY,p.y);maxY=fmaxf(maxY,p.y);
            }
            maxX=fmaxf(maxX,steeredFrontTip+bodyMargin);
            bodies[i]=rectangle((minX+maxX)*.5f,(minY+maxY)*.5f,
                (maxX-minX)*.5f,(maxY-minY)*.5f,0.0f);
        }
        for (Point &p : bodies[i].p) {
            const float lx=p.x, ly=p.y;
            p={x+c*lx-s*ly,y+s*lx+c*ly};
        }
    }
}

// Include the placement reserve and cover the full range of moving rail positions.
inline bool safe(float x, float y, float headingDeg, int wheelSign,
                 bool keepBehindNearSeat, float bodyMargin=0.0f,
                 bool keepAheadMiddleSeat=false, float outsideWidth=125.0f,
                 float rearOverhang=40.0f, float frontAxle=100.0f,
                 float frontTip=125.0f, float steeredFrontTip=0.0f,
                 float fixedRailReserve=RAIL_FACE_RESERVE_MM) {
    if (!isfinite(x) || !isfinite(y) || !isfinite(headingDeg)) return false;
    Quad bodies[6];
    robotQuads(x,y,headingDeg,wheelSign,bodyMargin,bodies,
               outsideWidth,rearOverhang,frontAxle,frontTip,steeredFrontTip);
    constexpr float halfThickness=OBSTACLE_PARKING_LIMIT_THICKNESS_MM*0.5f;
    constexpr float halfDepth=OBSTACLE_PARKING_WIDTH_MM*0.5f;
    const Quad fixed=rectangle(OBSTACLE_PARKING_FIXED_RAIL_CENTER_X_MM,
        OBSTACLE_PARKING_RAIL_CENTER_Y_MM,halfThickness+fixedRailReserve,halfDepth,0);
    const Quad moving=rectangle(OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM-halfThickness,
        OBSTACLE_PARKING_RAIL_CENTER_Y_MM,
        halfThickness+RAIL_FACE_RESERVE_MM+OBSTACLE_PARKING_MOVING_RAIL_POSITION_RESERVE_MM,halfDepth,0);
    for (Quad &q : bodies) {
        float minimumY = INFINITY;
        for (Point &p : q.p) {
            if (p.y <= OBSTACLE_SOUTH_OUTER_WALL_Y_MM+RAIL_FACE_RESERVE_MM ||
                (keepBehindNearSeat && p.x >= OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM) ||
                (keepAheadMiddleSeat && p.x <= 0)) return false;
            minimumY = fminf(minimumY,p.y);
        }
        if (minimumY > OBSTACLE_PARKING_OPEN_END_FIELD_Y_MM) continue;
        if (overlaps(q,fixed) || overlaps(q,moving))
            return false;
    }
    return true;
}
// Pure geometric selection; called while braking at the first marker edge.
// Retain the established target if the extra reverse cannot fit. Final full
// wall/pillar/parking preflight in the path builder still applies afterwards.
inline float ccwObservationEntryX(float y,float headingDeg,float minimumX,
                                 float fallbackX,float radius,float arcMm) {
    if (!isfinite(y)||!isfinite(headingDeg)||radius<=0) return fallbackX;
    constexpr float rad=0.017453292519943295f;
    const int yOffsets[2]={-8,8},headingOffsets[3]={-1,0,1};
    for(float target=minimumX;target<fallbackX;target+=20) {
        bool accepted=true;
        for(int dy : yOffsets) for(int dh : headingOffsets) {
            float x=target-8,py=y+dy,h=(headingDeg+dh)*rad;
            for(float travel=0;travel<=arcMm+8;travel+=2) {
                if(!safe(x,py,h/rad,1,false,5,true)) {accepted=false;break;}
                const float next=h+2/radius;
                x-=radius*(sinf(next)-sinf(h));
                py+=radius*(cosf(next)-cosf(h));h=next;
            }
        }
        if(accepted)return target;
    }
    return fallbackX;
}
} // namespace parking_start_footprint
