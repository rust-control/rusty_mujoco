pub struct Mir(Vec<MirItem>);
impl Mir {
    pub fn iter(&self) -> impl Iterator<Item = &MirItem> {
        self.0.iter()
    }
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut MirItem> {
        self.0.iter_mut()
    }

    pub fn remove(&mut self, pred: impl Fn(&MirItem) -> bool) -> &mut Self {
        crate::util::order_storing_remove_all(&mut self.0, pred);
        self
    }

    pub fn insert_after(&mut self, pred: impl Fn(&MirItem) -> bool, new: MirItem) -> &mut Self {
        let index = self.iter().position(pred).unwrap_or(self.0.len());
        self.0.insert(index, new);
        self
    }

    pub fn insert_last(&mut self, new: MirItem) -> &mut Self {
        self.0.push(new);
        self
    }
}
impl std::fmt::Display for Mir {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        for mi in self.iter() {
            mi.fmt(f)?;
        }
        Ok(())
    }
}

pub enum MirItem {
    Const {
        doc: Option<Doc>,
        name: Ident,
        ty: Type,
        value: Expr,
    },
    TypeAlias {
        doc: Option<Doc>,
        name: Ident,
        original_type: Type,
    },
    Struct {
        doc: Option<Doc>,
        derives: Option<Vec<Ident>>,
        name: Ident,
        fields: Vec<StructField>,
    },
    Enum {
        doc: Option<Doc>,
        derives: Option<Vec<Ident>>,
        name: Ident,
        internal_type: Type,
        variants: Vec<EnumVariant>,
        bitflag_impls: Option<[String; 4]>,
    },
    Union {
        doc: Option<Doc>,
        derives: Option<Vec<Ident>>,
        name: Ident,
        fields: Vec<StructField>,
    },
    ExternStatic {
        doc: Option<Doc>,
        name: Ident,
        ty: Type,
    },
    ExternFn {
        doc: Option<Doc>,
        name: Ident,
        args: Vec<(Ident, Type)>,
        ret: Option<Type>,
    },
    Fn {
        doc: Option<Doc>,
        name: Ident,
        args: Vec<(Ident, Type)>,
        ret: Option<Type>,
        body: String,
    },
    Verbatim(String)
}
impl std::fmt::Display for MirItem {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        macro_rules! write_doc_if_some {
            ($f:expr, $doc:expr) => {
                if let Some(doc) = $doc {
                    write!($f, "{doc}")?;
                }
            };
        }
        macro_rules! write_derives_if_some {
            ($f:expr, $derives:expr) => {
                if let Some(derives) = $derives {
                    write!($f, "#[")?;
                    for d in derives {
                        write!($f, "{d},")?;
                    }
                    write!($f, "]")?;
                }
            };
        }
        match self {
            Self::Const { doc, name, ty, value } => {
                write_doc_if_some!(f, doc);
                write!(f, "pub const {name}: {ty} = {value};")?;
            }
            Self::TypeAlias { doc, name, original_type } => {
                write_doc_if_some!(f, doc);
                write!(f, "pub type {name} = {original_type};")?;
            }
            Self::Struct { doc, derives, name, fields } => {
                write_doc_if_some!(f, doc);
                write_derives_if_some!(f, derives);
                write!(f, "pub struct {name} {{")?;
                for field in fields {
                    write!(f, "{field}")?;
                }
                write!(f, "}}\n")?;
            }
            Self::Enum { doc, derives, name, internal_type, variants, bitflag_impls } => {
                write_doc_if_some!(f, doc);
                write_derives_if_some!(f, derives);
                write!(f, "#[repr(C)] pub struct {name}({internal_type});")?;
                write!(f, "impl {name} {{")?;
                for v in variants {
                    write!(f, "{v}")?;
                }
                write!(f, "}}")?;
                for bi in bitflag_impls.iter().flatten() {
                    write!(f, "{bi}")?;
                }
            }
            Self::Union { doc, derives, name, fields } => {
                write_doc_if_some!(f, doc);
                write_derives_if_some!(f, derives);
                write!(f, "#[repr(C)] pub union {name} {{")?;
                for field in fields {
                    write!(f, "{field}")?;
                }
                write!(f, "}}")?;
            }
            Self::ExternStatic { doc, name, ty } => {
                write_doc_if_some!(f, doc);
                write!(f, "static mut {name}: {ty};")?;
            }
            Self::ExternFn { doc, name, args, ret } => {
                write_doc_if_some!(f, doc);
                write!(f, "fn {name}(")?;
                for (n, ty) in args {
                    write!(f, "{n}: {ty},")?;
                }
                write!(f, ")")?;
                if let Some(ret) = ret {
                    write!(f, "-> {ret}")?;
                }
                write!(f, ";")?;
            }
            Self::Fn { doc, name, args, ret, body } => {
                write_doc_if_some!(f, doc);
                write!(f, "pub fn {name}(")?;
                for (n, ty) in args {
                    write!(f, "{n}: {ty},")?;
                }
                write!(f, ")")?;
                if let Some(ret) = ret {
                    write!(f, "-> {ret}")?;
                }
                write!(f, "{{ {body} }}")?;
            }
            Self::Verbatim(v) => write!(f, "{v}")?
        }
        Ok(())
    }
}

pub struct Ident(String);
impl Ident {
    fn new(raw: impl Into<String>) -> Option<Self> {
        let raw = raw.into();
        (raw.chars().all(|c| matches!(c, '0'..='9' | 'a'..='z' | 'A'..='Z' | '_'))
            && !raw.starts_with(|c| matches!(c, '0'..='9')))
            .then_some(Self(raw))
    }
    fn hir_convert(syn_ident: ::syn::Ident) -> Self {
        Self(syn_ident.to_string())
    }
}
impl std::ops::Deref for Ident {
    type Target = str;
    fn deref(&self) -> &Self::Target {
        &*self.0
    }
}
impl<S: AsRef<str>> PartialEq<S> for Ident {
    fn eq(&self, other: &S) -> bool {
        &self.0 == other.as_ref()
    }
}
impl std::fmt::Display for Ident {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

pub enum Type {
    SingleArray { elem: PtrableBaseType, len: usize },
    DoubleArray { elem: PtrableBaseType, leni: usize, leno: usize },
    PtrOfArray { mutable: bool, elem: PtrableBaseType, len: usize },
    OptionFnPtr {
        args: Vec<(Ident, PtrableBaseType)>,
        ret: Option<Box<PtrableBaseType>>,
    },
    PtrableBase(PtrableBaseType)
}
pub enum PtrableBaseType {
    SinglePtr { mutable: bool, elem: BaseType },
    DoublePtr { muto: bool, muti: bool, elem: BaseType },
    Base(BaseType),
}
pub enum BaseType {
    CInt,
    CUint,
    CVoid,
    CChar,
    Normal { path: Vec<Ident>, name: Ident }
}
impl Type {
    fn hir_convert(hir_ty: &::syn::Type) -> Option<Self> {
        let parse_len = |syn_expr: &syn::Expr| -> Option<usize> {
            match syn_expr {
                ::syn::Expr::Lit(::syn::ExprLit { lit: ::syn::Lit::Int(i), .. })
                    => i.base10_parse().ok(),
                _ => None
            }
        };
        match hir_ty {
            ::syn::Type::Ptr(::syn::TypePtr { mutability, elem, .. }) => match &**elem {
                ::syn::Type::Array(::syn::TypeArray { elem, len, .. }) => Some(Self::PtrOfArray {
                    mutable: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    elem: PtrableBaseType::hir_convert(elem)?,
                    len: parse_len(len)?,
                }),
                _ => PtrableBaseType::hir_convert(hir_ty).map(Self::PtrableBase)
            },
            ::syn::Type::Array(::syn::TypeArray { elem, len, .. }) => match &**elem {
                ::syn::Type::Array(::syn::TypeArray { elem, len: leni, .. }) => Some(Self::DoubleArray {
                    elem: PtrableBaseType::hir_convert(elem)?,
                    leni: parse_len(leni)?,
                    leno: parse_len(len)?,
                }),
                _ => Some(Self::SingleArray {
                    elem: PtrableBaseType::hir_convert(&*elem)?,
                    len: parse_len(len)?,
                }),
            },
            ::syn::Type::Path(::syn::TypePath { path: ::syn::Path { segments, .. }, .. }) => match segments.last().unwrap() {
                ::syn::PathSegment {
                    ident,
                    arguments: ::syn::PathArguments::AngleBracketed(::syn::AngleBracketedGenericArguments { args, .. }),
                } if ident == "Option" => match args.first().unwrap() {
                    ::syn::GenericArgument::Type(::syn::Type::FnPtr(::syn::TypeFnPtr {
                        unsafety: Some(_),
                        abi: Some(_),
                        inputs,
                        output,
                        ..
                    })) => Some(Self::OptionFnPtr {
                        args: inputs
                            .iter()
                            .map(|na| Some((
                                Ident::hir_convert(na.name.as_ref().expect("arg name in fnptr").0.clone()),
                                PtrableBaseType::hir_convert(&na.ty)?
                            )))
                            .collect::<Option<Vec<_>>>()?,
                        ret: match output {
                            ::syn::ReturnType::Default => None,
                            ::syn::ReturnType::Type(_, t) => Some(Box::new(PtrableBaseType::hir_convert(&**t)?)),
                        }
                    }),
                    _ => None
                },
                _ => None
            },
            _ => PtrableBaseType::hir_convert(hir_ty).map(Self::PtrableBase)
        }
    }
}
impl PtrableBaseType {
    fn hir_convert(hir_ty: &::syn::Type) -> Option<Self> {
        match hir_ty {
            ::syn::Type::Ptr(::syn::TypePtr { mutability, elem, .. }) => match &**elem {
                ::syn::Type::Ptr(::syn::TypePtr { mutability: muti, elem, .. }) => Some(Self::DoublePtr {
                    muto: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    muti: matches!(muti, ::syn::PointerMutability::Mut(_)),
                    elem: BaseType::hir_convert(elem)?,
                }),
                _ => Some(Self::SinglePtr {
                    mutable: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    elem: BaseType::hir_convert(elem)?,
                })
            },
            _ => BaseType::hir_convert(hir_ty).map(Self::Base)
        }
    }
}
impl BaseType {
    fn hir_convert(hir_ty: &::syn::Type) -> Option<Self> {
        macro_rules! type_eq {
            ($t:ident, $ty:ty) => {{
                let t: ::syn::Type = ::syn::parse_quote!($ty); $t == &t
            }};
        }
        if type_eq!(hir_ty, ::core::ffi::c_int) {
            Some(Self::CInt)
        } else if type_eq!(hir_ty, ::core::ffi::c_uint) {
            Some(Self::CUint)
        } else if type_eq!(hir_ty, ::core::ffi::c_void) {
            Some(Self::CVoid)
        } else {
            let ::syn::Type::Path(::syn::TypePath { path, .. }) = hir_ty else {
                return None;
            };
            let mut path = path.segments.iter();
            let name = {
                let last = path.next_back().unwrap();
                matches!(last.arguments, ::syn::PathArguments::None)
                    .then_some(Ident::hir_convert(last.ident.clone()))
            }?;
            let path = path
                .map(|s| Ident::hir_convert(s.ident.clone()))
                .collect();
            Some(Self::Normal { path, name })
        }
    }
}
impl std::fmt::Display for Type {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::SingleArray { elem, len } => {
                write!(f, "[{elem}; {len}]")?;
            }
            Self::DoubleArray { elem, leni, leno } => {
                write!(f, "[[{elem}; {leni}]; {leno}]")?;
            }
            Self::PtrOfArray { mutable, elem, len } => {
                write!(f, "*{} [{elem}; {len}]", if *mutable {"mut"} else {"const"})?;
            }
            Self::OptionFnPtr { args, ret } => {
                write!(f, "::core::option::Option<unsafe extern \"C\" fn(")?;
                for (n, t) in args {
                    write!(f, "{n}: {t},")?;
                }
                write!(f, ")")?;
                if let Some(ret) = ret {
                    write!(f, " -> {ret}")?;
                }
            }
            Self::PtrableBase(pb) => pb.fmt(f)?
        }
        Ok(())
    }
}
impl std::fmt::Display for PtrableBaseType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::SinglePtr { mutable, elem } => write!(
                f,
                "*{} {elem}",
                if *mutable {"mut"} else {"const"}
            ),
            Self::DoublePtr { muto, muti, elem } => write!(
                f,
                "*{} *{} {elem}",
                if *muto {"mut"} else {"const"},
                if *muti {"mut"} else {"const"}
            ),
            Self::Base(b) => b.fmt(f)
        }
    }
}
impl std::fmt::Display for BaseType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::CInt => write!(f, "::core::ffi::c_char"),
            Self::CUint => write!(f, "::core::ffi::c_uint"),
            Self::CVoid => write!(f, "::core::ffi::c_void"),
            Self::CChar => write!(f, "::core::ffi::c_char"),
            Self::Normal { path, name } => {
                for s in path {
                    write!(f, "{s}::")?;
                }
                write!(f, "{name}")?;
                Ok(())
            }
        }
    }
}

pub struct Doc {
    pub text: String,
    pub slicelen_note: Option<SliceLenNote>,
    pub nullable_note: Option<NullableNote>,
}
impl Doc {
    fn hir_extract(attrs: &[::syn::Attribute]) -> Option<Self> {
        let doc = attrs
            .iter()
            .find_map(|a| a
                .meta
                .require_name_value()
                .ok()
                .and_then(|nv| (nv.path.get_ident()? == "doc").then_some(nv))
            )?;
        let text = match &doc.value {
            ::syn::Expr::Lit(::syn::ExprLit { lit: ::syn::Lit::Str(s), .. }) => s.value(),
            _ => unreachable!()
        };
        if text.starts_with("----------") {
            return None;
        }
        let slice_size_note = SliceLenNote::extract(&text);
        let nullable_note = NullableNote::extract(&text);
        Some(Self { text, slicelen_note: slice_size_note, nullable_note })
    }
}
impl std::fmt::Display for Doc {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "#[doc = \"{}\"]", self.text)
    }
}

pub enum SliceLenNote {
    FieldXLit(Ident, usize),
    FieldXField(Ident, Ident),
    FieldXConst(Ident, Ident),
}
impl SliceLenNote {
    fn extract(text: &str) -> Option<Self> {
        text.strip_suffix(')')
            .and_then(|t| t.rsplit_once('(').map(|(_, t)| t))
            .and_then(|t| t.parse().ok())
    }
}
impl std::str::FromStr for SliceLenNote {
    type Err = ();
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let mut s = s.split(' ');
        let (Some(lhs), Some("x"), Some(rhs), None) = (
            s.next(), s.next(), s.next(), s.next()
        ) else {
            return Err(())
        };
        let lhs = Ident::new(lhs).ok_or(())?;
        if let Ok(rhs) = rhs.parse::<usize>() {
            Ok(Self::FieldXLit(lhs, rhs))
        } else if rhs.starts_with("mjN") {
            Ok(Self::FieldXConst(lhs, Ident::new(rhs).ok_or(())?))
        } else if let Some(rhs) = Ident::new(rhs) {
            Ok(Self::FieldXField(lhs, rhs))
        } else {
            Err(())
        }
    }
}

pub struct NullableNote {
    pub fields: Vec<Ident>,
}
impl NullableNote {
    fn extract(text: &str) -> Option<Self> {
        text.split_at(text.find("Nullable: ")?).1.parse().ok()
    }
}
impl std::str::FromStr for NullableNote {
    type Err = ();
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let s = s.strip_prefix("Nullable: ").ok_or(())?;
        let fields = s.split(", ").map(Ident::new).collect::<Option<Vec<_>>>().ok_or(())?;
        Ok(Self { fields })
    }
}

pub struct Expr(String);
impl std::fmt::Display for Expr {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

pub struct StructField {
    pub doc: Option<Doc>,
    pub vis: Vis,
    pub name: Ident,
    pub ty: Type,
}
impl std::fmt::Display for StructField {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(doc) = &self.doc {
            write!(f, "{doc}")?;
        }
        write!(f, "{} {}: {},", self.vis, self.name, self.ty)?;
        Ok(())
    }
}

pub enum Vis {
    Pub,
    PubCrate,
    Private,
}
impl std::fmt::Display for Vis {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Pub => "pub",
            Self::PubCrate => "pub(crate)",
            Self::Private => "",
        })
    }
}

pub struct EnumVariant {
    pub doc: Option<Doc>,
    pub name: Ident,
    pub repr: ::core::ffi::c_int,
}
impl std::fmt::Display for EnumVariant {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(doc) = &self.doc {
            write!(f, "{doc}")?;
        }
        write!(f, "pub const {}: Self = Self({});", self.name, self.repr)?;
        Ok(())
    }
}

pub struct Method {
    pub doc: Option<Doc>,
    pub name: Ident,
    pub self_arg: Option<SelfArg>,
    pub args: Vec<(Ident, Type)>,
    pub ret: Option<Type>,
    pub body: String,
}
impl std::fmt::Display for Method {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(doc) = &self.doc {
            write!(f, "{doc}")?;
        }
        write!(f, "pub fn {}(", self.name)?;
        if let Some(self_arg) = &self.self_arg {
            write!(f, "{self_arg}")?;
        }
        for (n, t) in &self.args {
            write!(f, ", {n}: {t}")?;
        }
        write!(f, ") ")?;
        if let Some(ret) = &self.ret {
            write!(f, "-> {ret} ")?;
        }
        write!(f, "{{ {} }}", self.body)?;
        Ok(())
    }
}

pub enum SelfArg {
    OwnedSelf,
    RefSelf,
    RefMutSelf,
}
impl std::fmt::Display for SelfArg {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::OwnedSelf => "self",
            Self::RefSelf => "&self",
            Self::RefMutSelf => "&mut self",
        })
    }
}

impl Mir {
    pub fn hir_convert(hir: crate::hir::Hir) -> Self {
        todo!()
    }

    pub fn finalize(self, file: impl AsRef<std::path::Path>) -> std::io::Result<()> {
        std::fs::write(file, format!("\
            //! DO NOT manually edit; AUTO-GENERATED by rusty_mujoco_bindgen v{}\n\
            {self}",
            std::env::var("CARGO_PKG_VERSION").unwrap()
        ))?;
        Ok(())
    }
}
