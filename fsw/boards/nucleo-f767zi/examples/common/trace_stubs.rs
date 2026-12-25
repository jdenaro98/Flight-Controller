//! No-op embassy-executor trace hooks for the bring-up examples.
//!
//! The board crate turns on embassy-executor's `trace` feature (CPU load in
//! `src/timing.rs`), and Cargo features apply to examples too, so every
//! example has to define these symbols or it fails to link.
//! Include with `#[path = "common/trace_stubs.rs"] mod trace_stubs;`.

#[no_mangle]
fn _embassy_trace_poll_start(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_executor_idle(_executor_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_begin(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_exec_end(_executor_id: u32, _task_id: u32) {}
#[no_mangle]
fn _embassy_trace_task_ready_begin(_executor_id: u32, _task_id: u32) {}
