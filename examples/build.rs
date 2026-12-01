fn main() {
    // Ensure `linkall.x` is passed when building workspace example binaries.
    println!("cargo:rustc-link-arg=-Tlinkall.x");
}
