//
// src/glslname.h (header-only, no GL): the loader's split between two answers that used to print
// as one line (#1611).
//
//   glGetUniformLocation returns INVALID for a uniform the program does not keep. Two very
//   different things cause that: the compiler dropped a uniform the source DECLARES and nothing
//   reads (routine -- every boot prints three), and the C++ side asked for a NAME NO STAGE HAS
//   (a typo, whose draw then silently skips the setUniform). Reflection alone cannot tell them
//   apart, because a dropped uniform is absent from the reflected list exactly like a typo. The
//   source can, so these two functions are what the loader consults, and they are pinned here
//   rather than through a shader that has to be broken to reach them.
//
//   The failure this cares about in both directions: a false "typo" is a loud wrong alarm on a
//   healthy boot, so the forgiving spellings are pinned as forgiving -- a uniform ARRAY asked as
//   "lut[3]" matches the declaration `lut`, and a uniform-block member asked as "Sun.dir" matches
//   its own name. The direction that must stay sharp is the near miss: a name one letter off, a
//   name that lives only in a comment, and a name that only appears as the FRONT of a longer
//   identifier are all not declared.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_glslname
//

#include "tchecks.h"
#include "glslname.h"

static void test_a_declared_name_and_a_near_miss() {
    const std::string vs = "#version 330\nuniform mat4 MVP;\nuniform mat4 Normal;\n"
                           "uniform float lut[64];\nvoid main() { gl_Position = MVP * Normal; }\n";
    CHECK(glslNames(vs, "MVP"), "a global uniform is named by its own source");
    CHECK(glslNames(vs, "lut[3]"), "a uniform array asked by element matches its declaration");
    CHECK(glslNames(vs, "lut"), "and matches it by name too");
    CHECK(!glslNames(vs, "Normall"), "one letter too many is not a declaration");
    CHECK(!glslNames(vs, "Norma"), "one letter short is not a declaration");
    CHECK(!glslNames(vs, "normal"), "GLSL is case sensitive and so is this");
    /* Deliberately loose, in the safe direction: the scan answers "does this code NAME this
       identifier anywhere", not "does it declare a UNIFORM of it". A non-uniform name reads as
       routine -- a missed alarm beats one shouted at every boot. So the looseness stays a choice. */
    CHECK(glslNames(vs, "gl_Position"), "a name in the code body counts as named");
    CHECK(!glslNames("", "MVP"), "and an empty source declares nothing");
}

static void test_the_prefix_trap() {
    /* A shader that declares MVPMATRIX does not answer a request for MVP. Without the identifier
       edges, the routine line would swallow a real typo whenever the two names share a prefix. */
    const std::string fs = "uniform mat4 MVPMATRIX;\nuniform vec3 cameraPosition;\n";
    CHECK(!glslNames(fs, "MVP"), "a longer declaration does not name a shorter ask");
    CHECK(glslNames(fs, "MVPMATRIX"), "and does name its own");
    CHECK(!glslNames(fs, "cameraPos"), "the same trap on the other declaration");
}

static void test_a_comment_is_not_a_declaration() {
    const std::string raw = "// uniform mat4 Gone;\n/* uniform vec3 ghost; */\n"
                            "uniform vec3 real;   // and mention of real again\n"
                            "// trailing comment about nothing";
    const std::string code = glslStripComments(raw);
    CHECK(!glslNames(code, "Gone"), "a commented-out declaration is not one");
    CHECK(!glslNames(code, "ghost"), "same through a block comment");
    CHECK(glslNames(code, "real"), "a live declaration survives its own trailing comment");
    CHECK(glslNames(raw, "Gone"), "the raw source DOES name it, which is why the strip is the step");
    CHECK(glslStripComments("a // b\nc").compare("a \nc") == 0, "line comments cut to the newline");
    CHECK(glslStripComments("a /* b */ c").compare("a  c") == 0, "block comments cut to the end");
    CHECK(glslStripComments("a /* unterminated").compare("a ") == 0,
          "an unterminated block comment runs to the end, as GLSL says it does");
}

static void test_a_block_member_is_forgiven() {
    const std::string code = "uniform Sun { vec3 dir; float intensity; };\n";
    CHECK(glslNames(code, "Sun.dir"), "a UBO member asked in GL's Block.member form matches");
    CHECK(glslNames(code, "Sun.intensity"), "and so does the second member");
    CHECK(glslNames(code, "Sun"), "the block itself is declared");
    CHECK(!glslNames(code, "Sun.pos"), "a member that is not there is still a typo");
}

int main() {
    test_a_declared_name_and_a_near_miss();
    test_the_prefix_trap();
    test_a_comment_is_not_a_declaration();
    test_a_block_member_is_forgiven();
    printf("test_glslname: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
