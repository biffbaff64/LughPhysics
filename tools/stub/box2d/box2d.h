// MINIMAL STUB of Box2D 2.4.x declarations - for syntax checking the shim only.
#pragma once
#include <cstdint>
#include <cfloat>
#define b2_pi 3.14159265359f
#define b2_maxManifoldPoints 2
struct b2Vec2 { float x,y; b2Vec2(){} b2Vec2(float a,float b):x(a),y(b){} void Set(float a,float b){x=a;y=b;} };
inline b2Vec2 operator+(b2Vec2 a,b2Vec2 b){return b2Vec2(a.x+b.x,a.y+b.y);}
inline b2Vec2 operator-(b2Vec2 a,b2Vec2 b){return b2Vec2(a.x-b.x,a.y-b.y);}
struct b2Rot { float s,c; };
struct b2Transform { b2Vec2 p; b2Rot q; };
struct b2MassData { float mass; b2Vec2 center; float I; };
struct b2AABB { b2Vec2 lowerBound, upperBound; };
struct b2Filter { uint16_t categoryBits=1, maskBits=0xFFFF; int16_t groupIndex=0; };
union b2ContactID { uint32_t key; };
struct b2ManifoldPoint { b2Vec2 localPoint; float normalImpulse, tangentImpulse; b2ContactID id; };
struct b2Manifold { enum Type{e_circles,e_faceA,e_faceB}; b2ManifoldPoint points[2]; b2Vec2 localNormal, localPoint; Type type; int32_t pointCount; };
struct b2WorldManifold { b2Vec2 normal; b2Vec2 points[2]; float separations[2]; };
struct b2ContactImpulse { float normalImpulses[2]; float tangentImpulses[2]; int32_t count; };
class b2Body; class b2Fixture; class b2Joint;
class b2Shape { public: enum Type{e_circle=0,e_edge=1,e_polygon=2,e_chain=3,e_typeCount=4}; Type m_type; float m_radius; Type GetType() const; int32_t GetChildCount() const; virtual ~b2Shape(); };
class b2CircleShape : public b2Shape { public: b2Vec2 m_p; };
class b2PolygonShape : public b2Shape { public: void Set(const b2Vec2*,int32_t); void SetAsBox(float,float); void SetAsBox(float,float,const b2Vec2&,float); b2Vec2 m_vertices[8]; int32_t m_count; };
class b2EdgeShape : public b2Shape { public: void SetOneSided(const b2Vec2&,const b2Vec2&,const b2Vec2&,const b2Vec2&); void SetTwoSided(const b2Vec2&,const b2Vec2&);
  b2Vec2 m_vertex0,m_vertex1,m_vertex2,m_vertex3; bool m_oneSided; };
class b2ChainShape : public b2Shape { public: void Clear(); void CreateLoop(const b2Vec2*,int32_t); void CreateChain(const b2Vec2*,int32_t,const b2Vec2&,const b2Vec2&);
  b2Vec2* m_vertices; int32_t m_count; b2Vec2 m_prevVertex,m_nextVertex; };
struct b2FixtureDef { const b2Shape* shape; float friction,restitution,density; bool isSensor; b2Filter filter; };
class b2Fixture { public: b2Shape::Type GetType() const; b2Shape* GetShape(); void SetSensor(bool); bool IsSensor() const; void SetFilterData(const b2Filter&); const b2Filter& GetFilterData() const; void Refilter();
  bool TestPoint(const b2Vec2&) const; void SetDensity(float); float GetDensity() const; float GetFriction() const; void SetFriction(float); float GetRestitution() const; void SetRestitution(float); };
enum b2BodyType { b2_staticBody=0,b2_kinematicBody,b2_dynamicBody };
struct b2BodyDef { b2BodyType type; b2Vec2 position; float angle; b2Vec2 linearVelocity; float angularVelocity,linearDamping,angularDamping; bool allowSleep,awake,fixedRotation,bullet,enabled; float gravityScale; };
class b2World;
class b2Body { public: b2Fixture* CreateFixture(const b2FixtureDef*); b2Fixture* CreateFixture(const b2Shape*,float); void DestroyFixture(b2Fixture*);
  void SetTransform(const b2Vec2&,float); const b2Transform& GetTransform() const; const b2Vec2& GetPosition() const; float GetAngle() const; const b2Vec2& GetWorldCenter() const; const b2Vec2& GetLocalCenter() const;
  void SetLinearVelocity(const b2Vec2&); const b2Vec2& GetLinearVelocity() const; void SetAngularVelocity(float); float GetAngularVelocity() const;
  void ApplyForce(const b2Vec2&,const b2Vec2&,bool); void ApplyForceToCenter(const b2Vec2&,bool); void ApplyTorque(float,bool); void ApplyLinearImpulse(const b2Vec2&,const b2Vec2&,bool); void ApplyAngularImpulse(float,bool);
  float GetMass() const; float GetInertia() const; b2MassData GetMassData() const; void SetMassData(const b2MassData*); void ResetMassData();
  b2Vec2 GetWorldPoint(const b2Vec2&) const; b2Vec2 GetWorldVector(const b2Vec2&) const; b2Vec2 GetLocalPoint(const b2Vec2&) const; b2Vec2 GetLocalVector(const b2Vec2&) const;
  b2Vec2 GetLinearVelocityFromWorldPoint(const b2Vec2&) const; b2Vec2 GetLinearVelocityFromLocalPoint(const b2Vec2&) const;
  float GetLinearDamping() const; void SetLinearDamping(float); float GetAngularDamping() const; void SetAngularDamping(float); void SetGravityScale(float); float GetGravityScale() const;
  void SetType(b2BodyType); b2BodyType GetType() const; void SetBullet(bool); bool IsBullet() const; void SetSleepingAllowed(bool); bool IsSleepingAllowed() const; void SetAwake(bool); bool IsAwake() const;
  void SetEnabled(bool); bool IsEnabled() const; void SetFixedRotation(bool); bool IsFixedRotation() const; };
enum b2JointType { e_unknownJoint };
class b2Joint { public: b2JointType GetType() const; b2Body* GetBodyA(); b2Body* GetBodyB(); b2Vec2 GetAnchorA() const; b2Vec2 GetAnchorB() const; b2Vec2 GetReactionForce(float) const; float GetReactionTorque(float) const; bool IsEnabled() const; bool GetCollideConnected() const; b2Joint* GetNext(); };
struct b2JointDef { b2Body* bodyA; b2Body* bodyB; bool collideConnected; };
void b2LinearStiffness(float& stiffness,float& damping,float hz,float ratio,const b2Body* a,const b2Body* b);
#define LOCALS(T) const b2Vec2& GetLocalAnchorA() const; const b2Vec2& GetLocalAnchorB() const;
class b2DistanceJoint : public b2Joint { public: LOCALS() float SetLength(float); float GetLength() const; float SetMinLength(float); float SetMaxLength(float); float GetMaxLength() const; void SetStiffness(float); float GetStiffness() const; void SetDamping(float); float GetDamping() const; };
struct b2DistanceJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB; float length,minLength,maxLength,stiffness,damping; };
class b2MouseJoint : public b2Joint { public: void SetTarget(const b2Vec2&); const b2Vec2& GetTarget() const; void SetMaxForce(float); float GetMaxForce() const; void SetStiffness(float); float GetStiffness() const; void SetDamping(float); float GetDamping() const; };
struct b2MouseJointDef : b2JointDef { b2Vec2 target; float maxForce,stiffness,damping; };
class b2WeldJoint : public b2Joint { public: LOCALS() float GetReferenceAngle() const; void SetStiffness(float); float GetStiffness() const; void SetDamping(float); float GetDamping() const; };
struct b2WeldJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB; float referenceAngle,stiffness,damping; };
class b2WheelJoint : public b2Joint { public: LOCALS() const b2Vec2& GetLocalAxisA() const; float GetJointTranslation() const; float GetJointAngularSpeed() const; void EnableMotor(bool); bool IsMotorEnabled() const; void SetMotorSpeed(float); float GetMotorSpeed() const; void SetMaxMotorTorque(float); float GetMaxMotorTorque() const; float GetMotorTorque(float) const; void SetStiffness(float); float GetStiffness() const; void SetDamping(float); float GetDamping() const; };
struct b2WheelJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB,localAxisA; bool enableMotor; float maxMotorTorque,motorSpeed,stiffness,damping; };
class b2FrictionJoint : public b2Joint { public: LOCALS() void SetMaxForce(float); float GetMaxForce() const; void SetMaxTorque(float); float GetMaxTorque() const; };
struct b2FrictionJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB; float maxForce,maxTorque; };
class b2GearJoint : public b2Joint { public: b2Joint* GetJoint1(); b2Joint* GetJoint2(); void SetRatio(float); float GetRatio() const; };
struct b2GearJointDef : b2JointDef { b2Joint *joint1,*joint2; float ratio; };
class b2MotorJoint : public b2Joint { public: void SetLinearOffset(const b2Vec2&); const b2Vec2& GetLinearOffset() const; void SetAngularOffset(float); float GetAngularOffset() const; void SetMaxForce(float); float GetMaxForce() const; void SetMaxTorque(float); float GetMaxTorque() const; void SetCorrectionFactor(float); float GetCorrectionFactor() const; };
struct b2MotorJointDef : b2JointDef { b2Vec2 linearOffset; float angularOffset,maxForce,maxTorque,correctionFactor; };
class b2PrismaticJoint : public b2Joint { public: LOCALS() const b2Vec2& GetLocalAxisA() const; float GetReferenceAngle() const; float GetJointTranslation() const; float GetJointSpeed() const; bool IsLimitEnabled() const; void EnableLimit(bool); float GetLowerLimit() const; float GetUpperLimit() const; void SetLimits(float,float); bool IsMotorEnabled() const; void EnableMotor(bool); void SetMotorSpeed(float); float GetMotorSpeed() const; void SetMaxMotorForce(float); float GetMaxMotorForce() const; float GetMotorForce(float) const; };
struct b2PrismaticJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB,localAxisA; float referenceAngle; bool enableLimit; float lowerTranslation,upperTranslation; bool enableMotor; float maxMotorForce,motorSpeed; };
class b2PulleyJoint : public b2Joint { public: b2Vec2 GetGroundAnchorA() const; b2Vec2 GetGroundAnchorB() const; float GetLengthA() const; float GetLengthB() const; float GetRatio() const; };
struct b2PulleyJointDef : b2JointDef { b2Vec2 groundAnchorA,groundAnchorB,localAnchorA,localAnchorB; float lengthA,lengthB,ratio; };
class b2RevoluteJoint : public b2Joint { public: LOCALS() float GetReferenceAngle() const; float GetJointAngle() const; float GetJointSpeed() const; bool IsLimitEnabled() const; void EnableLimit(bool); float GetLowerLimit() const; float GetUpperLimit() const; void SetLimits(float,float); bool IsMotorEnabled() const; void EnableMotor(bool); void SetMotorSpeed(float); float GetMotorSpeed() const; void SetMaxMotorTorque(float); float GetMaxMotorTorque() const; float GetMotorTorque(float) const; };
struct b2RevoluteJointDef : b2JointDef { b2Vec2 localAnchorA,localAnchorB; float referenceAngle; bool enableLimit; float lowerAngle,upperAngle; bool enableMotor; float motorSpeed,maxMotorTorque; };
class b2Contact { public: b2Manifold* GetManifold(); void GetWorldManifold(b2WorldManifold*) const; bool IsTouching() const; void SetEnabled(bool); bool IsEnabled() const; b2Contact* GetNext(); b2Fixture* GetFixtureA(); b2Fixture* GetFixtureB(); int32_t GetChildIndexA() const; int32_t GetChildIndexB() const;
  void SetFriction(float); float GetFriction() const; void ResetFriction(); void SetRestitution(float); float GetRestitution() const; void ResetRestitution(); void SetTangentSpeed(float); float GetTangentSpeed() const; };
class b2ContactFilter { public: virtual ~b2ContactFilter(){} virtual bool ShouldCollide(b2Fixture*,b2Fixture*){return true;} };
class b2ContactListener { public: virtual ~b2ContactListener(){} virtual void BeginContact(b2Contact*){} virtual void EndContact(b2Contact*){} virtual void PreSolve(b2Contact*,const b2Manifold*){} virtual void PostSolve(b2Contact*,const b2ContactImpulse*){} };
class b2RayCastCallback { public: virtual ~b2RayCastCallback(){} virtual float ReportFixture(b2Fixture*,const b2Vec2&,const b2Vec2&,float)=0; };
class b2QueryCallback { public: virtual ~b2QueryCallback(){} virtual bool ReportFixture(b2Fixture*)=0; };
class b2World { public: b2World(const b2Vec2&); ~b2World(); void SetAllowSleeping(bool); b2Body* CreateBody(const b2BodyDef*); void DestroyBody(b2Body*); b2Joint* CreateJoint(const b2JointDef*); void DestroyJoint(b2Joint*);
  void SetContactFilter(b2ContactFilter*); void SetContactListener(b2ContactListener*); void Step(float,int32_t,int32_t); void ClearForces(); void SetWarmStarting(bool); void SetContinuousPhysics(bool);
  int32_t GetProxyCount() const; int32_t GetBodyCount() const; int32_t GetJointCount() const; int32_t GetContactCount() const; void SetGravity(const b2Vec2&); b2Vec2 GetGravity() const; bool IsLocked() const; void SetAutoClearForces(bool); bool GetAutoClearForces() const;
  void QueryAABB(b2QueryCallback*,const b2AABB&) const; void RayCast(b2RayCastCallback*,const b2Vec2&,const b2Vec2&) const; b2Contact* GetContactList(); b2Joint* GetJointList(); };
