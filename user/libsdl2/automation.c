// SDL2 testautomation launcher for krnl's serial console.
// SPDX-License-Identifier: GPL-2.0-only
#include <SDL2/SDL.h>
#include <SDL2/SDL_test.h>
#include <stdio.h>

extern SDLTest_TestSuiteReference *testSuites[];
extern int SDL2_AutomationMain(int argc, char **argv);

static void SDLCALL serial_log(void *data, int category, SDL_LogPriority priority, const char *message)
{
    (void)data;
    (void)category;
    (void)priority;
    puts(message);
}

int main(int argc, char **argv)
{
    // SDL2's harness accepts --filter and --seed but has no --list option.
    if (argc == 2 && !SDL_strcmp(argv[1], "--list")) {
        for (int i = 0; testSuites[i]; ++i) {
            const SDLTest_TestSuiteReference *suite = testSuites[i];
            printf("Test suite: %s\n", suite->name);
            for (int j = 0; suite->testCases[j]; ++j) {
                const SDLTest_TestCaseReference *test = suite->testCases[j];
                printf("      test: %s%s\n", test->name, test->enabled ? "" : " (disabled)");
            }
        }
        puts("Exit code: 0");
        return 0;
    }
    SDL_LogSetOutputFunction(serial_log, NULL);
    SDL_LogSetPriority(SDL_LOG_CATEGORY_TEST, SDL_LOG_PRIORITY_INFO);
    return SDL2_AutomationMain(argc, argv);
}
