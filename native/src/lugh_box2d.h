// LughBox2D native shim for Box2D 2.4.x
//
// Flat C exports that mirror the JNI layer of LibGDX's gdx-box2d, so the C# side
// (LughPhysics) can P/Invoke them. Most of lugh_box2d_generated.cpp is generated from
// the C++ bodies that were kept alongside each DllImport (see tools/gen_native.py).
#pragma once

#include <box2d/box2d.h>

#include <cmath>
#include <cstdint>
#include <mutex>
#include <unordered_map>

#if defined( _WIN32 )
    #define LUGH_API extern "C" __declspec( dllexport )
#else
    #define LUGH_API extern "C" __attribute__( ( visibility( "default" ) ) )
#endif

// The generated bodies were written against JNI types.
typedef int64_t jlong;
typedef int32_t jint;
typedef float   jfloat;
typedef bool    jboolean;

// ----------------------------------------------------------------------------
// Callbacks into managed code (replaces JNIEnv/jobject + GetMethodID)
// ----------------------------------------------------------------------------

typedef void  ( *LughContactEventFn )( void* ctx, int64_t contact );
typedef void  ( *LughContactPairFn )( void* ctx, int64_t contact, int64_t other );
typedef bool  ( *LughReportFixtureFn )( void* ctx, int64_t fixture );
typedef float ( *LughReportRayFixtureFn )( void* ctx, int64_t fixture, float px, float py, float nx, float ny, float fraction );
typedef bool  ( *LughShouldCollideFn )( void* ctx, int64_t fixtureA, int64_t fixtureB );
typedef bool  ( *LughUseDefaultFilterFn )( void* ctx );

struct LughCallbacks
{
    void*                  ctx             = nullptr;
    LughContactEventFn     beginContact    = nullptr;
    LughContactEventFn     endContact      = nullptr;
    LughContactPairFn      preSolve        = nullptr;
    LughContactPairFn      postSolve       = nullptr;
    LughReportFixtureFn    reportFixture   = nullptr;
    LughReportRayFixtureFn reportRay       = nullptr;
    LughShouldCollideFn    shouldCollide   = nullptr;
    LughUseDefaultFilterFn useDefaultFilter = nullptr;
};

LughCallbacks lughGetCallbacks( const b2World* world );

// ----------------------------------------------------------------------------
// Globals used by the (original) native bodies
// ----------------------------------------------------------------------------

extern b2ContactFilter   defaultFilter;
extern b2ContactListener defaultListener;

inline b2BodyType getBodyType( int type )
{
    switch ( type )
    {
        case 0: return b2_staticBody;
        case 1: return b2_kinematicBody;
        case 2: return b2_dynamicBody;
        default: return b2_staticBody;
    }
}

// ----------------------------------------------------------------------------
// Box2D 2.4 replaced "frequency (Hz) + damping ratio" with "stiffness + damping" on
// the distance, mouse, weld and wheel joints. gdx-box2d (and therefore LughPhysics)
// exposes Hz / ratio, so we remember the Hz / ratio pair per joint and convert with
// b2LinearStiffness whenever either changes.
// ----------------------------------------------------------------------------

void  lughSpringRegister( const b2Joint* joint, float hz, float ratio );
void  lughSpringForget( const b2Joint* joint );
bool  lughSpringLookup( const b2Joint* joint, float& hz, float& ratio );

template< class J >
inline void lughSpringApply( J* joint, float hz, float ratio )
{
    float stiffness = 0.0f;
    float damping   = 0.0f;
    b2LinearStiffness( stiffness, damping, hz, ratio, joint->GetBodyA(), joint->GetBodyB() );
    joint->SetStiffness( stiffness );
    joint->SetDamping( damping );
    lughSpringRegister( joint, hz, ratio );
}

template< class J >
inline void lughSpringSetFrequency( J* joint, float hz )
{
    float oldHz = 0.0f, ratio = 0.0f;
    lughSpringLookup( joint, oldHz, ratio );
    lughSpringApply( joint, hz, ratio );
}

template< class J >
inline void lughSpringSetDampingRatio( J* joint, float ratio )
{
    float hz = 0.0f, oldRatio = 0.0f;
    lughSpringLookup( joint, hz, oldRatio );
    lughSpringApply( joint, hz, ratio );
}

template< class J >
inline float lughSpringGetFrequency( J* joint )
{
    float hz = 0.0f, ratio = 0.0f;
    lughSpringLookup( joint, hz, ratio );
    return hz;
}

template< class J >
inline float lughSpringGetDampingRatio( J* joint )
{
    float hz = 0.0f, ratio = 0.0f;
    lughSpringLookup( joint, hz, ratio );
    return ratio;
}

// ----------------------------------------------------------------------------
// Callback adapters. These replace the JNI-based Custom* classes in World.cpp.
// ----------------------------------------------------------------------------

class CustomContactFilter : public b2ContactFilter
{
public:
    explicit CustomContactFilter( const b2World* world ) : cb( lughGetCallbacks( world ) ) {}

    bool ShouldCollide( b2Fixture* fixtureA, b2Fixture* fixtureB ) override
    {
        if ( !cb.shouldCollide || ( cb.useDefaultFilter && cb.useDefaultFilter( cb.ctx ) ) )
        {
            return defaultFilter.ShouldCollide( fixtureA, fixtureB );
        }

        return cb.shouldCollide( cb.ctx, ( int64_t )fixtureA, ( int64_t )fixtureB );
    }

private:
    LughCallbacks cb;
};

class CustomContactListener : public b2ContactListener
{
public:
    explicit CustomContactListener( const b2World* world ) : cb( lughGetCallbacks( world ) ) {}

    void BeginContact( b2Contact* contact ) override
    {
        if ( cb.beginContact ) cb.beginContact( cb.ctx, ( int64_t )contact );
    }

    void EndContact( b2Contact* contact ) override
    {
        if ( cb.endContact ) cb.endContact( cb.ctx, ( int64_t )contact );
    }

    void PreSolve( b2Contact* contact, const b2Manifold* oldManifold ) override
    {
        if ( cb.preSolve ) cb.preSolve( cb.ctx, ( int64_t )contact, ( int64_t )oldManifold );
    }

    void PostSolve( b2Contact* contact, const b2ContactImpulse* impulse ) override
    {
        if ( cb.postSolve ) cb.postSolve( cb.ctx, ( int64_t )contact, ( int64_t )impulse );
    }

private:
    LughCallbacks cb;
};

class CustomRayCastCallback : public b2RayCastCallback
{
public:
    explicit CustomRayCastCallback( const b2World* world ) : cb( lughGetCallbacks( world ) ) {}

    float ReportFixture( b2Fixture* fixture, const b2Vec2& point, const b2Vec2& normal, float fraction ) override
    {
        if ( !cb.reportRay ) return 0.0f;
        return cb.reportRay( cb.ctx, ( int64_t )fixture, point.x, point.y, normal.x, normal.y, fraction );
    }

private:
    LughCallbacks cb;
};

class CustomQueryCallback : public b2QueryCallback
{
public:
    explicit CustomQueryCallback( const b2World* world ) : cb( lughGetCallbacks( world ) ) {}

    bool ReportFixture( b2Fixture* fixture ) override
    {
        if ( !cb.reportFixture ) return false;
        return cb.reportFixture( cb.ctx, ( int64_t )fixture );
    }

private:
    LughCallbacks cb;
};
