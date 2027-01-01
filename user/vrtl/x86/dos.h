// vrtl: the services of BIOS and DOS for real-mode programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/x86_regs.h"
#include "dpmi.h"
#include "ems.h"
#include "mouse.h"
#include "xms.h"
#include "machine.h"

#include <string>
#include <vector>

namespace vrtl {

constexpr uint32_t linear(uint16_t seg, uint64_t off) { return (static_cast<uint32_t>(seg) << 4) + static_cast<uint16_t>(off); }

// The BIOS: each vector points to a stub in ROM whose OUT comes to service().
class Bios : public Firmware {
public:
    Bios(Vm& vm, Console& console) : _vm(vm), _console(console) {}
    ~Bios();
    bool add_disk(const char* spec);   // FILE or FILE,ro, before install(): the next hard disk of INT 13h; prints why not
    bool add_floppy(const char* spec); // FILE or FILE,ro: floppy drive A: (0x00) / B: (0x01)
    bool boot_disk(Machine& machine, uint8_t drive = 0x80); // boots MBR/floppy/El Torito sector 0 to 0000:7C00
    size_t disk_count() const { return _disks.size(); }
    size_t floppy_count() const { return _floppies.size(); }
    int disk_fd(size_t i, uint64_t& bytes, bool& read_only) const;
    int floppy_fd(size_t i, uint64_t& bytes, bool& read_only) const;

    // Puts the ROM, the vectors and the data area into the memory.
    void install(Machine& machine);
    void service(Machine& machine, abi::x86::VmRegs& regs) final;
    void video_service(Machine& machine, abi::x86::VmRegs& regs, uint8_t function) final;
    void call_int10_sync(Machine& machine, abi::x86::VmRegs& regs, uint16_t stack_seg, uint16_t stack_sp);
    void type(Machine& machine, uint8_t c) override;
    bool room(Machine& machine) const override;
    Mouse* mouse() override { return &_mouse; }

protected:
    virtual void dos(uint32_t /*vector*/) {}
    virtual void dpmi(uint32_t /*stub*/) {}
    virtual void rom_call(uint32_t /*at*/) {} // an OUT of other code in the ROM

    uint8_t al() const { return static_cast<uint8_t>(_g->rax); }
    uint8_t ah() const { return static_cast<uint8_t>(_g->rax >> 8); }
    static void set16(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
    static void set_low(uint64_t& r, uint32_t v) { r = (r & ~0xFFull) | (v & 0xFFu); }
    static void set_high(uint64_t& r, uint32_t v) { r = (r & ~0xFF00ull) | (v & 0xFFu) << 8; }
    static void set_seg(abi::x86::VmSeg& s, uint16_t seg) {
        const bool unreal = s.limit > 0xFFFFu;
        s = {seg, unreal ? s.attrib : hw::kSegData16, unreal ? s.limit : 0xFFFFu, static_cast<uint64_t>(seg) << 4};
    }
    void set_flag(uint64_t flag, bool on); // of the caller, on its stack

    // Lets the caller wait for an interrupt and then call again.
    void again() { _g->rip = (_g->rip & ~7ull) | 3u; }
    bool key(bool take, uint16_t& code); // scan code and character
    void put_char(uint8_t c, uint8_t color = 15); // on the screen, or to the terminal if that shows the text

    template <class T> T bda(uint32_t at) const { return _vm.get<T>(0x400u + at); }
    template <class T> void set_bda(uint32_t at, T v) { _vm.put(0x400u + at, v); }

    Vm& _vm;
    Console& _console;
    Machine* _machine = nullptr;
    abi::x86::VmRegs* _g = nullptr;
    bool _extended = true; // INT 15h tells of the memory above the first megabyte

private:
    // How the BIOS finds the pixels of the mode
    enum class Layout : uint8_t { kText, kCga, kPlanes, k256, kLinear };

    void video();
    void palette();
    void fonts();
    void set_mode(uint8_t mode);
    void enter_mode(uint8_t number, Layout layout, uint32_t width, uint32_t height, uint32_t char_height, bool clear);
    void show_cursor();
    void video_state();
    uint32_t save_video(uint32_t at, bool save, bool restore); // returns the bytes of the state
    void install_video();
    bool text_mode() const { return _layout == Layout::kText; }
    uint32_t text_base() const;
    bool vbe(); // false if there is no such function
    bool vbe_mode_info(uint32_t number, uint32_t at);
    bool vbe_set_mode(uint32_t number);
    void vbe_info(uint32_t at);
    bool vbe_window(bool wide);
    bool vbe_pitch();
    bool vbe_start();
    void vbe_palette(uint32_t at);
    void wait_retrace();
    uint32_t columns() const;
    uint32_t rows() const;
    uint32_t cell(uint8_t page, uint32_t row, uint32_t column) const;
    uint8_t pixel(uint8_t page, uint32_t x, uint32_t y) const;
    void plot(uint8_t page, uint32_t x, uint32_t y, uint8_t color);
    void draw(uint8_t page, uint8_t c, uint8_t color, uint32_t row, uint32_t column);
    void scroll(uint8_t lines, uint8_t attribute, uint32_t top, uint32_t left, uint32_t bottom, uint32_t right, bool down);
    void teletype(uint8_t c, uint8_t color);
    void ansi_exec(uint8_t cmd);
    void keyboard_irq();
    void push_key(uint16_t code);
    void system();
    void clock();
    void move_block();
    struct Disk {
        int fd;
        uint64_t sectors;
        uint32_t heads;
        uint32_t spt;
        bool read_only;
    };
    void disk();
    uint8_t disk_transfer(const Disk& d, uint64_t sector, uint32_t count, uint32_t at, int how, uint32_t& done); // how: read, write, verify

    Layout _layout = Layout::kText;
    uint32_t _width = 0, _height = 0; // pixels of graphics modes
    uint16_t _vbe_mode = 0;           // or 0
    uint64_t _wait_until = 0;
    std::vector<uint8_t> _escape;
    uint8_t _ansi_state = 0, _ansi_attr = 0x07, _ansi_nparams = 0;
    uint16_t _ansi_params[8]{}, _ansi_saved = 0;
    bool _ansi_used = false;
    std::vector<Disk> _disks;
    std::vector<Disk> _floppies;
    Mouse _mouse{_vm};
    uint8_t _disk_status = 0;
};

class Dos : public Bios {
public:
    Dos(Vm& vm, Console& console) : Bios(vm, console) {}
    ~Dos();

    // Loads the first program; the registers are set for its entry.
    bool start(Machine& machine, const char* path, int argc, char** argv);
    int exit_code() const { return _exit_code; }
    void set_ems(uint32_t mib) { _ems_mib = mib; } // before start()
    void set_dpmi(int mode) { _dpmi_mode = mode; } // -1=off, 0=auto, 1=on
    bool add_drive(char letter, const char* path, bool read_only = false, bool is_cd = false);
    bool add_cdrom(const char* path);
    bool cdda_playing() const { return __atomic_load_n(&_cdda_playing, __ATOMIC_ACQUIRE) && !__atomic_load_n(&_cdda_paused, __ATOMIC_ACQUIRE); }
    void mix_cdda(int32_t* stereo_accum, size_t frames, uint32_t rate);
    bool audio_active() const override { return cdda_playing(); }
    void mix_audio(int32_t* stereo_accum, size_t frames, uint32_t rate) override { mix_cdda(stereo_accum, frames, rate); }

    bool protected_mode() const override { return _dpmi.protected_mode(); }
    bool takes(uint32_t vector) const override { return _dpmi.takes(vector); }
    uint32_t vm86_run_flags() const override { return _dpmi.vm86_run_flags(); }
    void interrupt(abi::x86::VmRegs& regs, uint32_t vector) override { _dpmi.interrupt(regs, vector); }
    void fault(abi::x86::VmRegs& regs, uint32_t vector, uint32_t error) override { _dpmi.fault(regs, vector, error); }

    // Memory blocks; allocate() returns 0 and the others an error if they cannot.
    uint16_t allocate(uint32_t paragraphs, uint16_t owner, uint16_t& largest);
    uint16_t release(uint16_t segment);
    uint16_t resize(uint16_t segment, uint32_t paragraphs, uint16_t& largest);
    uint16_t psp() const { return _psp; }
    void set_psp(uint16_t psp) { _psp = psp; }
    uint16_t dta_seg() const { return _dta[0]; }
    uint16_t dta_off() const { return _dta[1]; }
    void set_dta(uint16_t seg, uint16_t off) { _dta[0] = seg, _dta[1] = off; }
    bool is_console_handle(uint16_t handle) const;
    bool direct_io(uint16_t handle, bool write, uint32_t linear_addr, uint32_t total, uint32_t& done, uint16_t& err);
    void call_int21_sync(abi::x86::VmRegs& regs, uint16_t stack_seg, uint16_t stack_sp);

private:
    enum Error : uint16_t {
        kOk = 0, kBadFunction = 1, kNoFile = 2, kNoPath = 3, kNoHandles = 4, kDenied = 5, kBadHandle = 6, kNoMemory = 8, kBadBlock = 9, kBadFormat = 11, kBadDrive = 15,
        kIsCurrent = 16, kOtherDevice = 17, kNoMoreFiles = 18, kExists = 80,
    };
    struct File {
        enum Kind : uint8_t { kFree, kConsole, kNull, kHost, kIso } kind = kFree;
        int fd = -1;
        uint32_t refs = 0;
        std::string path; // of the host
        uint8_t drive = 0;
        bool read_only = false;
        bool fcb_owned = false;
        uint16_t fcb_psp = 0;
        uint8_t iso_drive = 0;
        uint64_t iso_offset = 0;
        uint32_t iso_size = 0, iso_pos = 0;
        int64_t host_pos = 0, host_synced_pos = 0, host_size = -1;
    };
    struct CueTrack {
        uint8_t number = 1;
        bool audio = false;
        uint32_t start_lba = 0, length_lba = 0;
        uint64_t byte_offset = 0;
        int fd = -1;
        uint32_t sector_size = 2048; // 2048 (ISO) or 2352 (raw BIN/CD-DA)
        uint32_t data_offset = 0;    // 0 (ISO) or 16 (MODE1/2352)
    };
    struct Drive {
        std::string root;
        std::string cwd = "\\";
        int dir_fd = -1;
        int iso_fd = -1;
        uint32_t iso_root_lba = 0, iso_root_size = 0;
        uint32_t iso_sector_size = 2048, iso_data_offset = 0;
        std::vector<CueTrack> tracks;
        std::vector<int> extra_fds;
        bool mounted = false, read_only = false, is_cd = false;
    };
    struct Frame { // of a process: its last call of DOS
        abi::x86::VmRegs regs;
        uint16_t psp, dta[2];
    };
    struct Entry {
        char name[13]; // for DOS
        uint8_t attribute;
        uint16_t time, date;
        uint32_t size;
        std::string host; // its name there
        int64_t modified;
    };
    struct LongSearch { // of the functions for long names
        bool used = false;
        uint16_t psp = 0;
        std::vector<Entry> entries;
        size_t next = 0;
        std::string pattern;
        uint8_t allowed = 0, required = 0;
    };

    void dos(uint32_t vector) override;
    void dpmi(uint32_t stub) override { _dpmi.stub(*_g, stub); }
    void rom_call(uint32_t at) override;
    void int21();
    void install_country();
    void national();
    void parse_name();
    void result(uint16_t ax) { set16(_g->rax, ax), set_flag(hw::kEflagsCf, false); }
    void fail(uint16_t error);
    void answer(uint16_t error) { error ? fail(error) : set_flag(hw::kEflagsCf, false); }
    std::string text(uint32_t at, char end = 0) const;

    // Characters
    bool read_char(uint8_t& c); // false: again() was called, or the program ended
    void read_line();
    void echo(uint8_t c);

    void merge_free();

    // Programs
    uint16_t read_program(const std::string& path, Image& image, std::string& name, uint8_t& exec_drv) const;
    uint16_t execute(const std::string& path, uint16_t environment, const std::string& tail, bool run, uint32_t block);
    uint16_t overlay(const std::string& path, uint16_t segment, uint16_t factor);
    void make_psp(uint16_t segment, uint16_t parent, uint16_t top);
    void remember();
    void end(uint8_t code, uint8_t how, uint32_t keep = 0);

    // Files
    bool canonical(const std::string& name, std::string& out, uint8_t* drive_out = nullptr) const; // \DIR\FILE.EXT
    uint16_t host_path(const std::string& name, std::string& out, bool create = false, uint8_t* drive_out = nullptr) const;
    uint16_t resolve_dir_fd(uint8_t drv, const std::string& canon, int& dir_fd) const;
    uint16_t resolve_parent_fd(uint8_t drv, const std::string& canon, int& parent_fd, std::string& leaf, bool create = false) const;
    int open_host(const std::string& host, int flags, uint16_t& error, uint8_t drive = 2, int64_t* out_size = nullptr) const;
    bool sync_host_pos(File& f);
    void note_host_size(const std::string& path, int64_t size, const File* skip = nullptr);
    bool iso_read_sector(const Drive& d, uint32_t lba, uint8_t* out2048) const;
    bool parse_cue(const char* cue_path, Drive& d);
    bool iso_lookup(uint8_t drive, const std::string& canon, uint32_t& lba, uint32_t& size, bool& is_dir) const;
    bool iso_list(uint8_t drive, const std::string& canon);
    bool mscdex();
    static uint16_t dos_error();
    File* file(uint16_t handle);
    uint16_t jft(uint16_t psp, uint32_t& at) const;
    uint16_t open_file(const std::string& name, uint8_t mode, int flags, uint16_t& handle);
    uint16_t new_handle(uint8_t index, uint16_t& handle);
    void close_index(uint8_t index);
    uint16_t close_handle(uint16_t handle);
    void read_file();
    void write_file();
    void extended_open();
    uint16_t find(bool first);
    bool start_search(const std::string& directory, uint16_t& slot); // lists it, and remembers it for the next rounds
    bool resume_search(uint16_t slot);
    uint16_t open_index(const std::string& name, uint8_t mode, int flags, size_t& index);
    void fcb(); // the functions with file control blocks
    uint8_t fcb_transfer(uint32_t at, uint32_t records, bool random, bool write, uint32_t& done);
    uint8_t fcb_search(uint32_t at, bool extended, uint8_t attribute, bool first);
    uint8_t fcb_each(uint32_t at, bool rename);
    void long_names(); // INT 21h, AH=71h
    uint16_t long_find(bool first);
    bool list(const std::string& directory);
    void device_control();
    void file_time();

    HighMemory _high{_vm};
    Dpmi _dpmi{_vm, *this, _high};
    Xms _xms{_vm, _high};
    Ems _ems{_vm, &_high};
    uint32_t _ems_mib = 0;
    int _dpmi_mode = 0;
    Drive _drives[26]{};
    uint8_t _cur_drive = 2; // C:
    std::vector<std::string> _extra_env;
    std::vector<File> _files;
    std::vector<Frame> _frames;
    std::vector<std::string> _searched; // directories, whose number a search keeps in the program's memory
    std::vector<Entry> _listing;        // of the last one
    std::vector<LongSearch> _long_searches;
    bool _long = false, _umb_link = false; // names are taken as they are, not cut to what DOS has
    size_t _listed = ~size_t{0}, _searched_next = 0;
    std::string _line, _input; // being typed; typed and not yet read
    size_t _input_at = 0;
    uint16_t _psp = 0, _dta[2] = {}, _last_error = 0, _child_code = 0, _strategy = 0;
    int _exit_code = -1;
    // CD-DA Redbook audio playback state (44.1 kHz stereo 16-bit PCM)
    Mutex _cdda_mutex;
    uint8_t _cdda_drive = 0;
    bool _cdda_playing = false, _cdda_paused = false;
    uint32_t _cdda_start_lba = 0, _cdda_end_lba = 0, _cdda_cur_lba = 0;
    uint64_t _cdda_sample_pos = 0, _cdda_sample_end = 0, _cdda_frac = 0;
    uint32_t _cdda_cache_lba = ~0u;
    uint8_t _cdda_cache_drive = 0xFFu;
    int16_t _cdda_cache_pcm[588 * 2]{};
};

} // namespace vrtl
