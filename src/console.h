#pragma once

// console.h -- puts a shell's console back on the -mwindows exe (whose std
// handles are dead when started from a shell). Call first in main().

void reattach_console();
