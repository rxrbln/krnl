// A 32-bit Windows program: x87 exceptions reach its handler with their code, address and state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// The exit status is the first step that failed, 0 without one.

struct Record {
    unsigned code, flags;
    struct Record* next;
    unsigned address;
};
struct Context {
    unsigned flags, debug[6], control, status, tags, ip, cs, data, ds;
    unsigned char st[80];
    unsigned cr0, segments[4], edi, esi, ebx, edx, ecx, eax, ebp, eip;
};
struct Registration {
    void *next, *handler;
};

unsigned code, address, status, in_handler;
struct {
    double result, one, zero, huge;
    unsigned control;
} fp = {0, 1, 0, 1e308};

static int handler(struct Record* r, void* frame, struct Context* c, void* dispatcher) {
    __asm__ volatile("fnstcw %0" : "=m"(in_handler)); // the program's, without the exception
    __asm__ volatile("fld1\n\t fstps %0" : "=m"(frame)); // no exception is pending
    code = r->code, address = r->address, status = c->status & 0xFFFF;
    c->control |= 0x3F, c->status = 0x3800, c->tags = 0x3FFF; // one register, with -2
    for (int i = 0; i < 10; i++) c->st[i] = "\0\0\0\0\0\0\0\x80\0\xC0"[i];
    while (*(unsigned*)c->eip != 0x90909090) c->eip++; // the nops behind the instructions
    return 0;                                          // ExceptionContinueExecution
}

// %0 is the address of fp
#define RAISE(control_word, insns)                                                                                \
    do {                                                                                                          \
        code = address = status = 0, fp.result = 0, fp.control = control_word;                                    \
        __asm__ volatile("fninit\n\t fldcw 32(%0)\n\t" insns "\n\t fwait\n\t"                                     \
                         "nop\n\t nop\n\t nop\n\t nop\n\t fstpl (%0)\n\t fninit"                                  \
                         : : "r"(&fp) : "memory", "eax", "ecx", "edx");                                           \
    } while (0)

static int run(void) {
    RAISE(0x37F, "fldl 8(%0)\n\t fdivl 16(%0)"); // masked
    if (code || fp.result != 1 / fp.zero) return 1;
    RAISE(0x37B, "fldl 8(%0)\n\t fdivl 16(%0)");
    if (code != 0xC000008E || (status & 0xBF) != 0x84) return 2;
    if (fp.result != -2) return 3; // the handler's register
    if ((in_handler & 0xFFFF) != 0x37B) return 4;
    if ((*(unsigned*)address & 0xFFF8FF) != 0x1070DC) return 5; // fdivl 16(%0)
    RAISE(0x37E, "fldl 16(%0)\n\t fdivl 16(%0)");
    if (code != 0xC0000090 || fp.result != -2) return 6;
    RAISE(0x377, "fldl 24(%0)\n\t fmull 24(%0)\n\t fstpl 24(%0)");
    if (code != 0xC0000091 || fp.huge != 1e308) return 7;
    RAISE(0x37E, "fstp %%st(0)");
    if (code != 0xC0000092 || (status & 0x41) != 0x41) return 8;
    return 0;
}

int main(void) {
    struct Registration r = {0, (void*)handler};
    __asm__ volatile("movl %%fs:0, %%eax\n\t movl %%eax, %0\n\t movl %1, %%fs:0" : "=m"(r.next) : "r"(&r) : "eax", "memory");
    int failed = run();
    __asm__ volatile("movl %0, %%fs:0" : : "r"(r.next) : "memory");
    return failed;
}
