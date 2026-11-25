pub struct Hir(Vec<::syn::Item>);

impl IntoIterator for Hir {
    type Item = ::syn::Item;
    type IntoIter = std::vec::IntoIter<::syn::Item>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.into_iter()
    }
}

impl Hir {
    pub fn iter(&self) -> impl Iterator<Item = &::syn::Item> {
        self.0.iter()
    }
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut ::syn::Item> {
        self.0.iter_mut()
    }

    pub fn remove(&mut self, pred: impl Fn(&::syn::Item) -> bool) -> &mut Self {
        crate::util::order_storing_remove_all(&mut self.0, pred);
        self
    }

    pub fn insert_after(&mut self, pred: impl Fn(&::syn::Item) -> bool, new: ::syn::Item) -> &mut Self {
        let index = self.iter().position(pred).unwrap_or(self.0.len());
        self.0.insert(index, new);
        self
    }

    pub fn insert_last(&mut self, new: ::syn::Item) -> &mut Self {
        self.0.push(new);
        self
    }
}

#[derive(Default)]
pub struct HirGenOptions {
    pub heap_structs: &'static [&'static str],
    pub constify_mjn_variants: bool,
}

impl Hir {
    pub fn new(
        include_dir: impl AsRef<std::path::Path>,
        options: HirGenOptions,
    ) -> std::io::Result<Self> {
        #[derive(Debug)]
        struct TrimUnderscoreCallbacks;
        impl bindgen::callbacks::ParseCallbacks for TrimUnderscoreCallbacks {
            fn item_name(&self, item_info: bindgen::callbacks::ItemInfo) -> Option<String> {
                /*
                    This finally oversets non-suffixed name (like `mjData`)
                    to/over its original name (like `mjData_`).
                */
                item_info.name.strip_suffix('_').map(str::to_owned)
            }
        }

        #[derive(Debug)]
        struct MakeMjnVariantGlobalConstCallbacks;
        impl bindgen::callbacks::ParseCallbacks for MakeMjnVariantGlobalConstCallbacks {
            fn enum_variant_behavior(
                &self,
                _enum_name: Option<&str>,
                original_variant_name: &str,
                _variant_value: bindgen::callbacks::EnumVariantValue,
            ) -> Option<bindgen::callbacks::EnumVariantCustomBehavior> {
                /*
                    This generates const like:
                    ```
                    pub const mjNTEXROLE: mjtTextureRole = mjtTextureRole::mjNTEXROLE;
                    ```
                    at module top for `mjN*` variants.
                */
                original_variant_name
                    .starts_with("mjN")
                    .then_some(bindgen::callbacks::EnumVariantCustomBehavior::Constify)
            }
        }

        let mut builder = ::bindgen::builder()
            /* common */
            .header_contents("bindgen.h", "#include \"mujoco.h\"")
            .clang_args([
                format!("-I{}", include_dir.as_ref().display()),
                format!("-I{}", include_dir.as_ref().join("mujoco").display()),
                format!("-fparse-all-comments"),
            ])
            .use_core()
            .size_t_is_usize(true)
            .layout_tests(false)
            /* for types */
            .default_visibility(bindgen::FieldVisibilityKind::Public)
            .prepend_enum_name(false)
            .newtype_enum("_?mj.+[^B]+_?")
            .bitfield_enum("_?mj.+Bit_?")
            .allowlist_type("_?mj.*")
            .parse_callbacks(Box::new(TrimUnderscoreCallbacks))
            /* for functions */
            .array_pointers_in_arguments(true)
            .merge_extern_blocks(true)
            .allowlist_function("_?mj.*")
            .allowlist_var("_?mj.*");
        if !options.heap_structs.is_empty() {
            builder = builder
                .no_copy(format!("({})_?", options.heap_structs.join("|")));
        }
        if options.constify_mjn_variants {
            builder = builder
                .parse_callbacks(Box::new(MakeMjnVariantGlobalConstCallbacks));
        }

        let mut buf = Vec::new();
        builder
            .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
            .generate()
            .map_err(std::io::Error::other)?
            .write(&mut buf)?;

        let buf = String::from_utf8(buf)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        let ::syn::File { items, .. } = ::syn::parse_file(&buf)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        Ok(Self(items))
    }
}
