#include "console.h"

#include <stdio.h>

/* The one TU that includes windows.h: it leaks TEXT/ERROR/IN/OUT/OPTIONAL/
   TRUE/far/near/INFINITE into the whole file, so it stays out of main.cpp. */
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

/* Std handles are invalid in a GUI-subsystem process until a console is
   attached -- but do NOT reopen over inherited/redirected handles: the log
   would go to the screen instead of the file. */
#ifdef _WIN32
void reattach_console() {
    const HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
    const HANDLE err = GetStdHandle(STD_ERROR_HANDLE);
    const bool out_gone = (out == nullptr || out == INVALID_HANDLE_VALUE);
    const bool err_gone = (err == nullptr || err == INVALID_HANDLE_VALUE);
    if(!out_gone && !err_gone) { return; }

    /* A console exists but NULL handles gives ERROR_ACCESS_DENIED;
       GetConsoleWindow() separates that from the no-console case. */
    if(!AttachConsole(ATTACH_PARENT_PROCESS) && GetConsoleWindow() == nullptr) {
        return;
    }
    if(out_gone) { freopen("CONOUT$", "w", stdout); }
    if(err_gone) { freopen("CONOUT$", "w", stderr); }
}
#else
void reattach_console() {}
#endif
