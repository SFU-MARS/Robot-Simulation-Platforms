"""Compile the local bounds with value-returning min/max and audit against scalar results."""
from pathlib import Path
import subprocess

from benchmarks import a14_p0_local as local


def vector_source(source, lower):
    # GCC 11 missed SIMD in nested reference-returning std::max expressions.
    # Match operand order including ties. Keep all FP flags and constants.
    text = local.instrument(source, lower)
    prefix, marker, body = text.partition('const float c=H[y];')
    assert marker and 'std::min(P[y]' in body and '0x1p-48f' in body
    functions = """static inline float vmax32(float a, float b) { return a < b ? b : a; }
static inline float vmin32(float a, float b) { return b < a ? b : a; }
"""
    return functions + prefix + marker + body.replace('std::max(', 'vmax32(').replace('std::min(', 'vmin32(')


def build_simd(out):
    libs = []
    for lower in (True, False):
        src = out/('lo.cpp' if lower else 'hi.cpp')
        src.write_text(vector_source(local.SOURCE.read_text(), lower))
        lib = src.with_suffix('.so')
        subprocess.run(['g++', *local.FLAGS, '-fopt-info-vec-optimized='+str(src.with_suffix('.log')),
                        str(src), '-o', str(lib)], check=True)
        libs.append(lib)
    return libs


if __name__ == '__main__':
    local.main(builder=build_simd)
