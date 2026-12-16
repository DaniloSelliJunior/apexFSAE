// Evita a janela de console extra no Windows em release.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

#[cfg(feature = "desktop")]
fn main() {
    apex_fsae_lib::run();
}

// Sem a feature "desktop" só existe o núcleo de física (usado em testes).
#[cfg(not(feature = "desktop"))]
fn main() {
    eprintln!("Compilado sem a feature `desktop`: use `cargo test --no-default-features`.");
}
