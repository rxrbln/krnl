// SPDX-License-Identifier: GPL-2.0-only
#include "SDL_internal.h"
#include "filesystem/SDL_sysfilesystem.h"

// krnl has no executable path query or per-user folder database.
char *SDL_SYS_GetBasePath(void) { SDL_Unsupported(); return NULL; }
char *SDL_SYS_GetExeName(void) { SDL_Unsupported(); return NULL; }
char *SDL_SYS_GetPrefPath(const char *org, const char *app)
{
    (void)org;
    (void)app;
    SDL_Unsupported();
    return NULL;
}
char *SDL_SYS_GetUserFolder(SDL_Folder folder)
{
    (void)folder;
    SDL_Unsupported();
    return NULL;
}
