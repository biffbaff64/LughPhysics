// Hand-written native support: world lifetime, callback registry, spring bookkeeping.
#include "lugh_box2d.h"

b2ContactFilter   defaultFilter;
b2ContactListener defaultListener;

// ----------------------------------------------------------------------------

static std::mutex                                         g_mutex;
static std::unordered_map< const b2World*, LughCallbacks > g_callbacks;
static std::unordered_map< const b2Joint*, std::pair< float, float > > g_springs;

LughCallbacks lughGetCallbacks( const b2World* world )
{
    std::lock_guard< std::mutex > lock( g_mutex );
    auto it = g_callbacks.find( world );
    return it != g_callbacks.end() ? it->second : LughCallbacks();
}

void lughSpringRegister( const b2Joint* joint, float hz, float ratio )
{
    std::lock_guard< std::mutex > lock( g_mutex );
    g_springs[ joint ] = std::make_pair( hz, ratio );
}

void lughSpringForget( const b2Joint* joint )
{
    std::lock_guard< std::mutex > lock( g_mutex );
    g_springs.erase( joint );
}

bool lughSpringLookup( const b2Joint* joint, float& hz, float& ratio )
{
    std::lock_guard< std::mutex > lock( g_mutex );
    auto it = g_springs.find( joint );

    if ( it == g_springs.end() )
    {
        hz = 0.0f;
        ratio = 0.0f;
        return false;
    }

    hz    = it->second.first;
    ratio = it->second.second;
    return true;
}

// ----------------------------------------------------------------------------
// World lifetime
// ----------------------------------------------------------------------------

LUGH_API int64_t lb2_World_NewWorld( float gravityX, float gravityY, bool doSleep )
{
    b2World* world = new b2World( b2Vec2( gravityX, gravityY ) );
    world->SetAllowSleeping( doSleep );
    return ( int64_t )world;
}

LUGH_API void lb2_World_jniDispose( int64_t addr )
{
    b2World* world = ( b2World* )addr;

    // Forget spring bookkeeping for any joints still alive in this world.
    for ( b2Joint* j = world->GetJointList(); j != nullptr; j = j->GetNext() )
    {
        lughSpringForget( j );
    }

    {
        std::lock_guard< std::mutex > lock( g_mutex );
        g_callbacks.erase( world );
    }

    delete world;
}

LUGH_API void lb2_World_SetCallbacks( int64_t addr,
                                      void*   ctx,
                                      void*   beginContact,
                                      void*   endContact,
                                      void*   preSolve,
                                      void*   postSolve,
                                      void*   reportFixture,
                                      void*   reportRayFixture,
                                      void*   shouldCollide,
                                      void*   useDefaultFilter )
{
    LughCallbacks cb;
    cb.ctx              = ctx;
    cb.beginContact     = ( LughContactEventFn )beginContact;
    cb.endContact       = ( LughContactEventFn )endContact;
    cb.preSolve         = ( LughContactPairFn )preSolve;
    cb.postSolve        = ( LughContactPairFn )postSolve;
    cb.reportFixture    = ( LughReportFixtureFn )reportFixture;
    cb.reportRay        = ( LughReportRayFixtureFn )reportRayFixture;
    cb.shouldCollide    = ( LughShouldCollideFn )shouldCollide;
    cb.useDefaultFilter = ( LughUseDefaultFilterFn )useDefaultFilter;

    std::lock_guard< std::mutex > lock( g_mutex );
    g_callbacks[ ( const b2World* )addr ] = cb;
}

// ----------------------------------------------------------------------------
// b2_velocityThreshold is a compile-time constant in Box2D 2.4, so it cannot be
// changed at runtime (it could in the 2.3 build that gdx-box2d shipped). The value is
// remembered so Get/Set round-trip, but it has no effect on the simulation unless you
// patch b2_settings.h to make it a variable.
// ----------------------------------------------------------------------------

static float g_velocityThreshold = 1.0f; // Box2D's built-in value

LUGH_API void lb2_World_setVelocityThreshold( float threshold )
{
    g_velocityThreshold = threshold;
}

LUGH_API float lb2_World_getVelocityThreshold()
{
    return g_velocityThreshold;
}
