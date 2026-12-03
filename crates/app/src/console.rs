//! The terminal of a command run on Windows. A release build there is a window program
//! (`windows_subsystem = "windows"`), so it starts without a console: a command such as
//! `nurbix convert a.step a.stl` typed in a terminal attaches to that terminal's console to
//! print. When the standard output already goes somewhere (a pipe, as when an AI assistant
//! starts `nurbix mcp`, or a file) nothing is changed. Elsewhere this does nothing.

#[cfg(windows)]
pub fn attach() {
    use std::ffi::c_void;
    #[link(name = "kernel32")]
    extern "system" {
        fn GetStdHandle(which: u32) -> *mut c_void;
        fn AttachConsole(process: u32) -> i32;
    }
    const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;
    const INVALID_HANDLE_VALUE: *mut c_void = -1isize as *mut c_void;
    // SAFETY: plain Win32 calls with constant arguments; neither keeps a pointer.
    unsafe {
        let out = GetStdHandle(STD_OUTPUT_HANDLE);
        if out.is_null() || out == INVALID_HANDLE_VALUE {
            // (fails harmlessly when started from Explorer: there is no parent console)
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

#[cfg(not(windows))]
pub fn attach() {}
