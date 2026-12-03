//! `#[java_struct]` / `#[java_enum]` / `#[java_field]` — inert marker
//! attributes for the `mps` Java-binding generator.
//!
//! Design intent (unlike the `java-bindgen` crate's `#[gen_jni]`): this crate
//! only provides **passthrough attribute macros**. A macro never changes the
//! Rust code; it leaves the annotation on the AST so `xtask gen-java` can read
//! it with `syn` and generate Java value classes (POJOs) from the
//! `#[repr(C)]` layout. That gives:
//!
//! 1. zero runtime dependencies — the annotation pulls in no JNI/`jni` code
//!    and is erased at compile time;
//! 2. alignment with the existing `ljni` + `jni!` convention: the Java side is
//!    driven by the functions `RigidBodyNative` exports, not by
//!    `java-bindgen`'s `JniClass` machinery;
//! 3. one generator that can scan several crates (mps-formula / mps-core /
//!    mps-cosmos) and produce a single consistent output.
//!
//! # Arguments are validated
//!
//! The macro is the only place that sees the attribute's tokens as *syntax*,
//! so it validates them and reports a `compile_error!` for:
//!
//! - an unknown key (a typo such as `packge = "..."`),
//! - a repeated key,
//! - a non-string value, or a missing value, where a string is required, and
//! - `#[java_field(type = "...")]`, which is rejected on purpose.
//!
//! Without this, `#[java_struct(package = "typo")]` — or a misspelled key —
//! silently fell back to the default package, and the generated Java landed in
//! a package nobody expected. The generator reads the same source text, so it
//! cannot tell a typo from an absent argument.
//!
//! # Parameters
//!
//! - `java_struct` / `java_enum`: `package = "..."` (Java package; defaults to
//!   `org.polaris2023.mps.ffi`) and `class = "..."` (Java class name; defaults
//!   to the PascalCase form of the Rust identifier).
//! - `java_field`: `skip` (do not generate accessors for this field) and
//!   `name = "..."` (Java accessor name override).
//!
//! Note that rustc does not allow an attribute macro in struct-field position
//! (`error: expected non-macro attribute, found attribute macro`), so
//! `#[java_field]` can only take effect once the annotation is consumed
//! through a derive helper or the generator's source scan. It is validated
//! exactly like the other two so that the diagnostics stay consistent when
//! that path lands.
//!
//! `java_field(type = "...")` used to be documented. It is gone: a Java type
//! string cannot override the C layout, and letting one change the accessor's
//! return type while the body still reads the Rust type's bytes just produces
//! code that compiles and reads the wrong width. Use the Rust type.
//!
//! Example:
//!
//! ```rust
//! use mps_bindgen_macro::java_struct;
//!
//! #[repr(C)]
//! #[java_struct(package = "org.polaris2023.mps_rigid_body.ffi")]
//! pub struct Vec3 { pub x: f64, pub y: f64, pub z: f64 }
//! ```
//!
//! The generator writes that struct to a Java source file (with a
//! `package org.polaris2023.mps_rigid_body.ffi;` header); where the file goes
//! is the caller's choice.

use proc_macro::TokenStream;
use quote::{ToTokens, quote};
use syn::parse::{ParseStream, Parser};
use syn::{DeriveInput, Ident, ItemEnum, LitStr, Token, parse_macro_input};

/// Validated `#[java_struct(...)]` / `#[java_enum(...)]` arguments.
struct ContainerArgs {
    /// `package = "..."`, if given.
    #[allow(dead_code)]
    package: Option<LitStr>,
    /// `class = "..."`, if given.
    #[allow(dead_code)]
    class: Option<LitStr>,
}

/// Validated `#[java_field(...)]` arguments.
struct FieldArgs {
    /// `skip`
    #[allow(dead_code)]
    skip: bool,
    /// `name = "..."`
    #[allow(dead_code)]
    name: Option<LitStr>,
}

/// Passthrough annotation: mark a `#[repr(C)]` struct for Java value-class
/// generation. The item is returned unchanged.
///
/// Only the attribute's arguments are checked; the item itself is parsed as a
/// `DeriveInput` so a non-item annotation is reported at the right span.
#[proc_macro_attribute]
pub fn java_struct(attr: TokenStream, item: TokenStream) -> TokenStream {
    if let Err(err) = parse_container_args(attr, "java_struct") {
        return pass_through_with_error(err, item);
    }
    let input = parse_macro_input!(item as DeriveInput);
    input.into_token_stream().into()
}

/// Passthrough annotation: mark a `#[repr(C)]` enum for Java constant-class
/// generation. The item is returned unchanged.
#[proc_macro_attribute]
pub fn java_enum(attr: TokenStream, item: TokenStream) -> TokenStream {
    if let Err(err) = parse_container_args(attr, "java_enum") {
        return pass_through_with_error(err, item);
    }
    let input = parse_macro_input!(item as ItemEnum);
    input.into_token_stream().into()
}

/// Field-level passthrough annotation: `skip` / `name = "..."`.
///
/// On an invalid argument the field is dropped from the output; a
/// `compile_error!` cannot be placed in field position, so the error message
/// is emitted on its own.
#[proc_macro_attribute]
pub fn java_field(attr: TokenStream, item: TokenStream) -> TokenStream {
    match parse_field_args(attr) {
        Ok(_) => item,
        Err(err) => err.to_compile_error().into(),
    }
}

/// Keep the item and prepend the error, so one bad argument does not also
/// produce "unknown type" errors from everything that used the item.
fn pass_through_with_error(err: syn::Error, item: TokenStream) -> TokenStream {
    let error = err.to_compile_error();
    let item: proc_macro2::TokenStream = item.into();
    quote! { #error #item }.into()
}

fn parse_container_args(attr: TokenStream, macro_name: &'static str) -> syn::Result<ContainerArgs> {
    let parser = move |input: ParseStream<'_>| parse_container_body(input, macro_name);
    Parser::parse(parser, attr)
}

fn parse_field_args(attr: TokenStream) -> syn::Result<FieldArgs> {
    let parser = |input: ParseStream<'_>| parse_field_body(input);
    Parser::parse(parser, attr)
}

fn parse_container_body(input: ParseStream<'_>, macro_name: &str) -> syn::Result<ContainerArgs> {
    let mut package: Option<LitStr> = None;
    let mut class: Option<LitStr> = None;

    while !input.is_empty() {
        let key: Ident = input.parse().map_err(|_| {
            syn::Error::new(
                input.span(),
                format!("`#[{macro_name}(...)]` takes `package = \"...\"` and `class = \"...\"`"),
            )
        })?;
        let key_name = key.to_string();
        let slot = match key_name.as_str() {
            "package" => &mut package,
            "class" => &mut class,
            other => {
                return Err(syn::Error::new(
                    key.span(),
                    format!(
                        "unknown argument `{other}` for `#[{macro_name}(...)]`; expected \
                         `package = \"...\"` or `class = \"...\"`"
                    ),
                ));
            }
        };
        if slot.is_some() {
            return Err(syn::Error::new(
                key.span(),
                format!("duplicate argument `{key_name}` for `#[{macro_name}(...)]`"),
            ));
        }
        input.parse::<Token![=]>().map_err(|_| {
            syn::Error::new(
                key.span(),
                format!("`{key_name}` needs a string value: `{key_name} = \"...\"`"),
            )
        })?;
        *slot = Some(parse_string_value(input, &key_name, macro_name)?);

        if input.is_empty() {
            break;
        }
        input.parse::<Token![,]>().map_err(|_| {
            syn::Error::new(
                input.span(),
                format!("expected `,` after `{key_name}` in `#[{macro_name}(...)]`"),
            )
        })?;
    }

    Ok(ContainerArgs { package, class })
}

fn parse_field_body(input: ParseStream<'_>) -> syn::Result<FieldArgs> {
    let mut skip = false;
    let mut name: Option<LitStr> = None;

    while !input.is_empty() {
        let key: Ident = input.parse().map_err(|_| {
            syn::Error::new(
                input.span(),
                "`#[java_field(...)]` takes `skip` and `name = \"...\"`",
            )
        })?;
        let key_name = key.to_string();
        match key_name.as_str() {
            "skip" => {
                if skip {
                    return Err(syn::Error::new(
                        key.span(),
                        "duplicate argument `skip` for `#[java_field(...)]`",
                    ));
                }
                if input.peek(Token![=]) {
                    return Err(syn::Error::new(
                        key.span(),
                        "`skip` is a flag: write `#[java_field(skip)]`, not `skip = ...`",
                    ));
                }
                skip = true;
            }
            "name" => {
                if name.is_some() {
                    return Err(syn::Error::new(
                        key.span(),
                        "duplicate argument `name` for `#[java_field(...)]`",
                    ));
                }
                input.parse::<Token![=]>().map_err(|_| {
                    syn::Error::new(key.span(), "`name` needs a string value: `name = \"...\"`")
                })?;
                name = Some(parse_string_value(input, &key_name, "java_field")?);
            }
            "type" => {
                return Err(syn::Error::new(
                    key.span(),
                    "`type = \"...\"` is not supported: a Java type spelling cannot override the \
                     C layout, so the accessor's return type must follow the Rust field type. \
                     Remove the argument or change the Rust type.",
                ));
            }
            other => {
                return Err(syn::Error::new(
                    key.span(),
                    format!(
                        "unknown argument `{other}` for `#[java_field(...)]`; expected `skip` or \
                         `name = \"...\"`"
                    ),
                ));
            }
        }

        if input.is_empty() {
            break;
        }
        input.parse::<Token![,]>().map_err(|_| {
            syn::Error::new(
                input.span(),
                format!("expected `,` after `{key_name}` in `#[java_field(...)]`"),
            )
        })?;
    }

    Ok(FieldArgs { skip, name })
}

/// A required string literal, with a message that names the key and the macro.
fn parse_string_value(
    input: ParseStream<'_>,
    key_name: &str,
    macro_name: &str,
) -> syn::Result<LitStr> {
    input.parse::<LitStr>().map_err(|err| {
        syn::Error::new(
            err.span(),
            format!("`{key_name}` in `#[{macro_name}(...)]` must be a string literal"),
        )
    })
}
