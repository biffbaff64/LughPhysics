LUGHPHYSICS
===========

C# BOX2D Wrapper for use with LughSharpFramework.

This library provides a simple and intuitive interface for using the Box2D physics engine in your C# projects. It is
designed to be easy to use and integrate with the LughSharpFramework, making it a great choice for game development and
other applications that require physics simulation.

Key Features:

- Easy-to-use API
- Seamless integration with LughSharpFramework
- Support for various physics simulation scenarios
- Optimized for performance
- Lightweight and memory-efficient

LughPhysics is a C# port of the library "gdx-box2d" that is used with the LibGDX game development framework.
Users of gdx-box2d can easily transition to LughPhysics and take advantage of its C# implementation.

LughPhysics contains a number of additional classes and features that extend the functionality of the original gdx-box2d
library, providing developers with more options and flexibility when working with Box2D in their C# projects. These can
be found in the "LughPhysics.Utils" namespace and can be easily integrated into your existing codebase.

        B2BodyDescriptor
        ----------------
        Represents a descriptor for the properties of a 2D physics body, including information
        for collision detection and physical interactions.

        BodyBuilder
        ------------
        A utility class for creating and configuring Box2D bodies in a more intuitive and
        streamlined manner.

        Box2DContactListener
        --------------------
        Contains methods for handling lists of contact listeners. Handles BeginContact, EndContact,
        PreSolve, and PostSolve events.

        CollisionFilter
        ---------------
        A Filter object used to filter collision pairs. This class is primarily intended for use
        with Box2D, but can be used with other physics engines as well.

        PhysicsBody
        -----------
        Represents a physics body that encapsulates properties and behaviors for managing a
        2D physics entity.

        PhysicsBodyType
        ---------------
        An enumeration representing the different types of physics bodies that can be created
        using the PhysicsBody class.


For more information and documentation, please visit
our [GitHub repository](https://github.com/yourusername/LughPhysics).



