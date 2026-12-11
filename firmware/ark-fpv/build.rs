//! Relinks the firmware when `memory.x` changes: cargo doesn't track linker scripts, so an edit
//! to the memory map alone would leave the last link's layout in the ELF.
fn main() {
    println!("cargo:rerun-if-changed=memory.x");
}
