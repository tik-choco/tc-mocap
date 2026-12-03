//! Print the shared, independently generated v2 interoperability fixture.
fn main() {
    println!(
        "{}",
        include_str!("../../../specs/test-vectors/pairing-v2.json")
    );
}
