#!/usr/bin/env python3
"""
gen_native.py - turn the JNI-style C++ bodies kept next to each DllImport in LughPhysics
into a flat C shim for Box2D 2.4.x, and keep the C# EntryPoints in sync.

    python tools/gen_native.py cpp     -> writes native/src/lugh_box2d_generated.cpp
    python tools/gen_native.py csharp  -> rewrites the [DllImport] attributes under Source/
    python tools/gen_native.py all     -> both

Run from the repository root (the folder that contains Source/ and native/).

Every extern is exported as   lb2_<ClassName>_<jniName>   (with _<arity> appended when a
class overloads the same name). The same function computes the name for both sides, so the
C# EntryPoint and the C export can never drift apart.
"""
import collections
import glob
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SRC = os.path.join(ROOT, 'Source')
OUT_CPP = os.path.join(ROOT, 'native', 'src', 'lugh_box2d_generated.cpp')

# Externs that are implemented by hand in lugh_box2d_support.cpp (still given a name here).
HAND_WRITTEN = {('World', 'NewWorld'), ('World', 'jniDispose'),
                ('World', 'setVelocityThreshold'), ('World', 'getVelocityThreshold'),
                ('World', 'SetCallbacks')}

EXTERN_RE = re.compile(
    r'(?P<attr>[ \t]*\[DllImport\((?P<attrargs>[^)]*)\)\][ \t]*\r?\n)'
    r'(?P<ret_attr>[ \t]*\[return:[^\]]*\][ \t]*\r?\n)?'
    r'(?P<indent>[ \t]*)(?P<mods>(?:private|public|internal)\s+static\s+extern)\s+'
    r'(?P<ret>[\w\[\]]+)\s+(?P<name>\w+)\s*\((?P<params>(?:[^()]|\([^()]*\))*)\)\s*;')

CTYPE = {'long': 'int64_t', 'int': 'int', 'float': 'float', 'bool': 'bool', 'short': 'int16_t',
         'void': 'void', 'float[]': 'float*', 'short[]': 'int16_t*', 'long[]': 'int64_t*'}


def read(path):
    with open(path, 'rb') as f:
        raw = f.read()
    bom = raw.startswith(b'\xef\xbb\xbf')
    text = raw.decode('utf-8-sig')
    return text, bom


def write(path, text, bom):
    with open(path, 'wb') as f:
        f.write((b'\xef\xbb\xbf' if bom else b'') + text.encode('utf-8'))


def class_of(path):
    return os.path.splitext(os.path.basename(path))[0]


def split_params(s):
    out = []
    # strip any attributes we added on a previous run (before splitting: [In, Out] has a comma)
    s = re.sub(r'\[(?:MarshalAs|In|Out)[^\]]*\]\s*', '', s)
    for p in s.split(','):
        p = ' '.join(p.split())
        if not p:
            continue
        t, n = p.rsplit(' ', 1)
        out.append((t, n))
    return out


def collect():
    """Return [(path, [match, ...])] with unique export names assigned."""
    files = []
    counts = collections.Counter()
    for path in sorted(glob.glob(os.path.join(SRC, '**', '*.cs'), recursive=True)):
        text, bom = read(path)
        ms = list(EXTERN_RE.finditer(text))
        if ms:
            files.append((path, text, bom, ms))
            for m in ms:
                counts[(class_of(path), m.group('name'))] += 1
    return files, counts


def export_name(cls, name, nparams, counts):
    base = 'lb2_%s_%s' % (cls, name)
    return base + '_%d' % nparams if counts[(cls, name)] > 1 else base


# ----------------------------------------------------------------------------------------
# C++ body processing
# ----------------------------------------------------------------------------------------

def comment_body(text_after):
    m = re.search(r'/\*(.*?)\*/', text_after, re.S)
    return m.group(1) if m else None


def dedent(body):
    lines = body.replace('\r\n', '\n').split('\n')
    while lines and not lines[0].strip():
        lines.pop(0)
    while lines and not lines[-1].strip():
        lines.pop()
    ind = min((len(l) - len(l.lstrip()) for l in lines if l.strip()), default=0)
    return [l[ind:].rstrip() for l in lines]


def norm_ident(s):
    return s.replace('_', '').lower()


def fix_param_names(params, body):
    """The C# names are sometimes spelled differently from the identifiers in the body
    (localAnchorAx vs localAnchorAX, invDt vs inv_dt). Use the spelling the body uses."""
    ids = set(re.findall(r'[A-Za-z_]\w*', body))
    out, warnings = [], []
    for t, n in params:
        if n in ids or n == 'addr':
            out.append((t, n))
            continue
        cand = [i for i in ids if norm_ident(i) == norm_ident(n)]
        if len(cand) == 1:
            out.append((t, cand[0]))
        else:
            out.append((t, n))
            warnings.append(n)
    return out, warnings


def transform_body(cls, name, body):
    b = body

    # .X/.Y were introduced by an over-eager rename; b2Vec2 only has lowercase members.
    b = re.sub(r'\.X\b', '.x', b)
    b = re.sub(r'\.Y\b', '.y', b)

    # JNI env/object -> world-keyed callback registry.
    b = re.sub(r'\(\s*env\s*,\s*object\s*\)', '(world)', b)
    b = b.replace('SetContactListener(0)', 'SetContactListener(&defaultListener)')

    # Box2D 2.4: GetMassData() returns the data by value.
    b = re.sub(r'b2MassData\s+m;\s*body->GetMassData\(\s*&m\s*\);', 'b2MassData m = body->GetMassData();', b)

    # Box2D 2.4 removed b2RopeJoint. The official replacement is a b2DistanceJoint with no
    # spring (stiffness 0) and min < max length, which acts as a rope.
    b = b.replace('b2RopeJointDef', 'b2DistanceJointDef').replace('b2RopeJoint', 'b2DistanceJoint')
    if cls == 'World' and name == 'jniCreateRopeJoint':
        b = b.replace('def.maxLength = maxLength;', 'def.length = maxLength;\ndef.minLength = 0.0f; // clamped to b2_linearSlop by Box2D\ndef.maxLength = maxLength;')

    # Box2D 2.3 -> 2.4 renames.
    b = b.replace('->SetActive(', '->SetEnabled(').replace('->IsActive(', '->IsEnabled(')
    b = b.replace('bodyDef.active', 'bodyDef.enabled')
    return b


SPRING_CLASS = {'DistanceJoint': 'b2DistanceJoint', 'MouseJoint': 'b2MouseJoint',
                'WeldJoint': 'b2WeldJoint', 'WheelJoint': 'b2WheelJoint'}


def override(cls, name, body):
    """Hand-written replacements for the parts of gdx-box2d that Box2D 2.4 changed."""
    # --- spring joints: Hz/ratio <-> stiffness/damping ---------------------------------
    if cls in SPRING_CLASS:
        jt = SPRING_CLASS[cls]
        cast = '%s* joint = (%s*)addr;' % (jt, jt)
        table = {
            'jniSetFrequency': cast + '\nlughSpringSetFrequency( joint, hz );',
            'jniGetFrequency': cast + '\nreturn lughSpringGetFrequency( joint );',
            'jniSetDampingRatio': cast + '\nlughSpringSetDampingRatio( joint, ratio );',
            'jniGetDampingRatio': cast + '\nreturn lughSpringGetDampingRatio( joint );',
            'jniSetSpringFrequencyHz': cast + '\nlughSpringSetFrequency( joint, hz );',
            'jniGetSpringFrequencyHz': cast + '\nreturn lughSpringGetFrequency( joint );',
            'jniSetSpringDampingRatio': cast + '\nlughSpringSetDampingRatio( joint, ratio );',
            'jniGetSpringDampingRatio': cast + '\nreturn lughSpringGetDampingRatio( joint );',
        }
        if name in table:
            return table[name]
    if cls == 'WheelJoint' and name == 'jniGetJointSpeed':
        return body.replace('GetJointSpeed', 'GetJointAngularSpeed')

    # --- joint creation: def.frequencyHz/dampingRatio no longer exist -------------------
    if cls == 'World' and re.match(r'jniCreate(Distance|Mouse|Weld|Wheel)Joint$', name):
        b = re.sub(r'\n[ \t]*def\.frequencyHz\s*=\s*frequencyHz;', '', body)
        b = re.sub(r'def\.dampingRatio\s*=\s*dampingRatio;',
                   'b2LinearStiffness( def.stiffness, def.damping, frequencyHz, dampingRatio, def.bodyA, def.bodyB );', b)
        b = re.sub(r'return\s*\(jlong\)\s*world->CreateJoint\(\s*&def\s*\);',
                   'b2Joint* joint = world->CreateJoint( &def );\n'
                   'lughSpringRegister( joint, frequencyHz, dampingRatio );\n'
                   'return (jlong)joint;', b)
        return b
    if cls == 'World' and name == 'jniDestroyJoint':
        return body.replace('world->DestroyJoint( joint );',
                            'lughSpringForget( joint );\nworld->DestroyJoint( joint );')

    # --- edge shape ---------------------------------------------------------------------
    if cls == 'EdgeShape':
        if name == 'jniSet':
            return body.replace('edge->Set(', 'edge->SetTwoSided(')
        if name in ('jniHasVertex0', 'jniHasVertex3'):
            return 'b2EdgeShape* edge = (b2EdgeShape*)addr;\nreturn edge->m_oneSided;'
        if name in ('jniSetHasVertex0', 'jniSetHasVertex3'):
            arg = 'hasVertex0' if name.endswith('0') else 'hasVertex3'
            return 'b2EdgeShape* edge = (b2EdgeShape*)addr;\nedge->m_oneSided = %s;' % arg

    # --- polygon shape: no GetVertex/GetVertexCount accessors in 2.4 ---------------------
    if cls == 'PolygonShape':
        if name == 'jniGetVertexCount':
            return 'b2PolygonShape* poly = (b2PolygonShape*)addr;\nreturn poly->m_count;'
        if name == 'jniGetVertex':
            return ('b2PolygonShape* poly = (b2PolygonShape*)addr;\n'
                    'const b2Vec2 v = poly->m_vertices[ index ];\n'
                    'verts[0] = v.x;\nverts[1] = v.y;')

    # --- chain shape --------------------------------------------------------------------
    if cls == 'ChainShape':
        if name == 'jniCreateChain':
            return ('b2ChainShape* chain = (b2ChainShape*)addr;\n'
                    'b2Vec2* verticesOut = new b2Vec2[numVertices];\n'
                    'for( int i = 0; i < numVertices; i++ )\n'
                    '    verticesOut[i] = b2Vec2(verts[offset+(i<<1)], verts[offset+(i<<1)+1]);\n'
                    '// Box2D 2.4 chains are one-sided and require ghost vertices. Extrapolate the\n'
                    '// end segments so the ends behave like "isolated" ends; override afterwards\n'
                    '// with SetPrevVertex / SetNextVertex if you need real neighbours.\n'
                    'b2Vec2 prev = verticesOut[0] + ( verticesOut[0] - verticesOut[1] );\n'
                    'b2Vec2 next = verticesOut[numVertices-1] + ( verticesOut[numVertices-1] - verticesOut[numVertices-2] );\n'
                    'chain->CreateChain( verticesOut, numVertices, prev, next );\n'
                    'delete[] verticesOut;')
        if name == 'jniSetPrevVertex':
            return 'b2ChainShape* chain = (b2ChainShape*)addr;\nchain->m_prevVertex.Set( x, y );'
        if name == 'jniSetNextVertex':
            return 'b2ChainShape* chain = (b2ChainShape*)addr;\nchain->m_nextVertex.Set( x, y );'
        if name == 'jniGetVertexCount':
            return 'b2ChainShape* chain = (b2ChainShape*)addr;\nreturn chain->m_count;'
        if name == 'jniGetVertex':
            return ('b2ChainShape* chain = (b2ChainShape*)addr;\n'
                    'const b2Vec2 v = chain->m_vertices[ index ];\n'
                    'verts[0] = v.x;\nverts[1] = v.y;')
    return None


def emit_cpp(files, counts):
    out = ['// GENERATED by tools/gen_native.py - do not edit by hand.',
           '// Regenerate after changing a native body in the C# sources, or edit the overrides',
           '// in the generator for anything that has to differ from the original gdx-box2d code.',
           '#include "lugh_box2d.h"', '']
    seen = set()
    problems = []
    for path, text, bom, ms in files:
        cls = class_of(path)
        out.append('// ' + '=' * 76)
        out.append('// %s' % os.path.relpath(path, ROOT).replace('\\', '/'))
        out.append('// ' + '=' * 76)
        out.append('')
        for i, m in enumerate(ms):
            name = m.group('name')
            params = split_params(m.group('params'))
            exp = export_name(cls, name, len(params), counts)
            assert exp not in seen, exp
            seen.add(exp)
            if (cls, name) in HAND_WRITTEN:
                out.append('// %s: implemented in lugh_box2d_support.cpp\n' % exp)
                continue

            end = ms[i + 1].start() if i + 1 < len(ms) else len(text)
            raw = comment_body(text[m.end():end])
            if raw is None:
                problems.append('%s.%s: no native body found' % (cls, name))
                continue

            body = '\n'.join(dedent(raw))
            body = transform_body(cls, name, body)
            ov = override(cls, name, body)
            if ov is not None:
                body = ov
            # Overrides either reuse the original body (original spelling of the params) or are
            # written with the C# names; fix_param_names handles both.
            cparams, warn = fix_param_names(params, body)
            for w in warn:
                # a parameter the body never mentions is harmless, but worth knowing about
                problems.append('%s.%s: parameter "%s" is not used by the body' % (cls, name, w))

            ret = CTYPE[m.group('ret')]
            plist = ', '.join('%s %s' % (CTYPE[t], n) for t, n in cparams)
            out.append('LUGH_API %s %s( %s )' % (ret, exp, plist))
            out.append('{')
            for line in dedent(body):
                out.append(('    ' + line) if line else '')
            out.append('}')
            out.append('')

    os.makedirs(os.path.dirname(OUT_CPP), exist_ok=True)
    with open(OUT_CPP, 'w', newline='\n', encoding='utf-8') as f:
        f.write('\n'.join(out))
    print('wrote %s (%d exports)' % (os.path.relpath(OUT_CPP, ROOT), len(seen)))
    for p in problems:
        print('  note:', p)
    return seen


# ----------------------------------------------------------------------------------------
# C# rewriting
# ----------------------------------------------------------------------------------------

def annotate_params(params_src, nl):
    parts = []
    for t, n in split_params(params_src):
        if t == 'bool':
            parts.append('[MarshalAs( UnmanagedType.U1 )] bool %s' % n)
        elif t.endswith('[]'):
            parts.append('[In, Out] %s %s' % (t, n))
        else:
            parts.append('%s %s' % (t, n))
    return parts


def patch_csharp(files, counts):
    changed = 0
    for path, text, bom, ms in files:
        cls = class_of(path)
        nl = '\r\n' if '\r\n' in text else '\n'
        pieces, last = [], 0
        for m in ms:
            params = split_params(m.group('params'))
            exp = export_name(cls, m.group('name'), len(params), counts)
            indent = m.group('indent')
            ret = m.group('ret')
            attr = '%s[DllImport( Box2D.Box2DDllFile, EntryPoint = "%s", CallingConvention = CallingConvention.Cdecl )]%s' % (indent, exp, nl)
            if ret == 'bool':
                attr += '%s[return: MarshalAs( UnmanagedType.U1 )]%s' % (indent, nl)
            plist = annotate_params(m.group('params'), nl)
            if len(plist) > 3:
                pad = indent + ' ' * 4
                sig = '(%s%s%s%s)' % (nl, pad, (',' + nl + pad).join(plist), nl + indent)
                sig = '(' + nl + pad + (',' + nl + pad).join(plist) + ' )'
            else:
                sig = '( ' + ', '.join(plist) + ' )' if plist else '()'
            decl = '%s%s %s %s%s;' % (indent, m.group('mods'), ret, m.group('name'), sig)
            pieces.append(text[last:m.start()])
            pieces.append(attr + decl)
            last = m.end()
        pieces.append(text[last:])
        new = ''.join(pieces)
        if new != text:
            write(path, new, bom)
            changed += 1
    print('patched DllImports in %d files' % changed)


if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    files, counts = collect()
    if mode in ('cpp', 'all'):
        emit_cpp(files, counts)
    if mode in ('csharp', 'all'):
        patch_csharp(files, counts)
