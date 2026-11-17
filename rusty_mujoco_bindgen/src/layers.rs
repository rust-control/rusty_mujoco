use crate::binding::*;

pub fn traits_layer(binding: &Binding, raw_mod_path: &str, functions_mod_path: &str) -> ::quote::__private::TokenStream {
    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();
    let functions_mod_path: ::syn::Path = ::syn::parse_str(functions_mod_path).unwrap();
    let mut t = ::quote::__private::TokenStream::new();
    for x in &binding.structs {
        match &*x.ident.to_string() {
            "mjVFS" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjVFS {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mj_deleteVFS(self); }
                        }
                    }
                });
            }
            "mjModel" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjModel {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mj_deleteModel(self); }
                        }
                    }
                });
            }
            "mjData" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjData {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mj_deleteData(self) }
                        }
                    }
                });
            }
            "mjSpec" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjSpec {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mj_deleteSpec(self) }
                        }
                    }
                });
            }
            "mjvScene" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjvScene {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mjv_freeScene(self) }
                        }
                    }
                });
            }
            "mjrContext" => {
                t.extend(::quote::quote! {
                    impl ::core::ops::Drop for #raw_mod_path::mjrContext {
                        fn drop(&mut self) {
                            // SAFETY: A Rust reference is a valid pointer.
                            unsafe { #functions_mod_path::mjr_freeContext(self) }
                        }
                    }
                });
            }
            _ => ()
        }
    }
    t
}

pub fn accessors_layer(binding: &Binding, raw_mod_path: &str) -> ::quote::__private::TokenStream {
    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();
    todo!()
}

pub fn functions_layer(binding: &Binding, raw_mod_path: &str) -> ::quote::__private::TokenStream {
    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();
    todo!()
}

