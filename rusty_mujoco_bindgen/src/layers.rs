use crate::binding::*;

pub fn traits_layer(binding: &Binding, raw_mod_path: &str) -> ::quote::__private::TokenStream {
    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();

    let impl_default = |ty: &::syn::Ident, defaultsetter: &'static str| {
        let defaultsetter = ::quote::format_ident!("{defaultsetter}");
        ::quote::quote! {
            impl ::core:default::Default for #raw_mod_path::#ty {
                fn default() -> Self {
                    let mut mu = ::core::mem::MaybeUninit::<Self>::uninit();
                    // SAFETY: Passing a pointer to a memory area of the correct type
                    unsafe {
                        #raw_mod_path::foreign::#defaultsetter(mu.as_mut_ptr());
                        mu.assume_init()
                    }
                }
            }
        }
    };

    let mut t = ::quote::__private::TokenStream::new();
    for x in &binding.structs {
        match &*x.ident.to_string() {
            "mjLROpt" => t.extend([
                impl_default(&x.ident, "mj_defaultLROpt"),
            ]),
            "mjOption" => t.extend([
                impl_default(&x.ident, "mj_defaultOption"),
            ]),
            "mjVisual" => t.extend([
                impl_default(&x.ident, "mj_defaultVisual"),
            ]),
            _ => ()
        }
    }
    t
}

pub fn accessors_layer(binding: &Binding, raw_mod_path: &str) -> ::quote::__private::TokenStream {
    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();
    let mut t = ::quote::__private::TokenStream::new();
    t
}

pub fn functions_layer(binding: &Binding, raw_mod_path: &str) -> ::quote::__private::TokenStream {
    use ::quote::ToTokens;

    let raw_mod_path: ::syn::Path = ::syn::parse_str(raw_mod_path).unwrap();
    let mut t = ::quote::quote! {
        #![allow(non_snake_case)]
        use #raw_mod_path::*;
    };
    for ::syn::ForeignItemStatic { attrs, ident, ty, .. } in &binding.foreign_statics {
        t.extend(::quote::quote! {
            #(#attrs)* /* #[doc = "..."] */
            pub fn #ident() -> &'static #ty {
                &#raw_mod_path::foreign::#ident
            }
        });
    }
    for x in &binding.foreign_functions {

    }
    t
}

