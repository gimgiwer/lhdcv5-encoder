fn main() {
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,liblhdcv5.so");
}
