fn main() {
    // O tauri-build só é necessário quando a ponte desktop está ligada.
    // Cargo expõe as features do pacote ao build script via variáveis de ambiente.
    if std::env::var_os("CARGO_FEATURE_DESKTOP").is_some() {
        tauri_build::build();
    }
}
