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
        derive: Option<Derive>,
        name: Ident,
        fields: Vec<StructField>,
    },
    Enum {
        doc: Option<Doc>,
        derive: Option<Derive>,
        name: Ident,
        internal_type: Type,
        variants: Vec<EnumVariant>,
        bitflag_impls: Option<Box<[String; 4]>>,
    },
    Union {
        doc: Option<Doc>,
        derive: Option<Derive>,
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
        macro_rules! write_if_some {
            ($f:expr, $item:expr) => {
                if let Some(item) = $item {
                    write!($f, "{item}")
                } else {
                    Ok(())
                }
            };
        }
        match self {
            Self::Const { doc, name, ty, value } => {
                write_if_some!(f, doc)?;
                write!(f, "pub const {name}: {ty} = {value};")?;
            }
            Self::TypeAlias { doc, name, original_type } => {
                write_if_some!(f, doc)?;
                write!(f, "pub type {name} = {original_type};")?;
            }
            Self::Struct { doc, derive, name, fields } => {
                write_if_some!(f, doc)?;
                write_if_some!(f, derive)?;
                write!(f, "pub struct {name} {{")?;
                for field in fields {
                    write!(f, "{field}")?;
                }
                write!(f, "}}\n")?;
            }
            Self::Enum { doc, derive, name, internal_type, variants, bitflag_impls } => {
                write_if_some!(f, doc)?;
                write_if_some!(f, derive)?;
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
            Self::Union { doc, derive, name, fields } => {
                write_if_some!(f, doc)?;
                write_if_some!(f, derive)?;
                write!(f, "#[repr(C)] pub union {name} {{")?;
                for field in fields {
                    write!(f, "{field}")?;
                }
                write!(f, "}}")?;
            }
            Self::ExternStatic { doc, name, ty } => {
                write_if_some!(f, doc)?;
                write!(f, "static mut {name}: {ty};")?;
            }
            Self::ExternFn { doc, name, args, ret } => {
                write_if_some!(f, doc)?;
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
                write_if_some!(f, doc)?;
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
    fn hir_convert(hir_ty: ::syn::Type) -> std::io::Result<Self> {
        let parse_len = |syn_expr: &syn::Expr| -> std::io::Result<usize> {
            (match syn_expr {
                ::syn::Expr::Lit(::syn::ExprLit { lit: ::syn::Lit::Int(i), .. })
                    => i.base10_parse().ok(),
                _ => None
            }).ok_or_else(|| std::io::Error::other(format!(
                "invalid HIR expression as length: `{}`",
                ::quote::ToTokens::to_token_stream(&syn_expr)
            )))
        };
        match &hir_ty {
            ::syn::Type::Ptr(::syn::TypePtr { mutability, elem, .. }) => match &**elem {
                ::syn::Type::Array(::syn::TypeArray { elem, len, .. }) => Ok(Self::PtrOfArray {
                    mutable: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    elem: PtrableBaseType::hir_convert(&**elem)?,
                    len: parse_len(len)?,
                }),
                _ => PtrableBaseType::hir_convert(&hir_ty).map(Self::PtrableBase)
            },
            ::syn::Type::Array(::syn::TypeArray { elem, len, .. }) => match &**elem {
                ::syn::Type::Array(::syn::TypeArray { elem, len: leni, .. }) => Ok(Self::DoubleArray {
                    elem: PtrableBaseType::hir_convert(&**elem)?,
                    leni: parse_len(leni)?,
                    leno: parse_len(len)?,
                }),
                _ => Ok(Self::SingleArray {
                    elem: PtrableBaseType::hir_convert(&**elem)?,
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
                    })) => Ok(Self::OptionFnPtr {
                        args: inputs
                            .iter()
                            .map(|na| Ok::<_, std::io::Error>((
                                Ident::hir_convert(na.name.as_ref().expect("arg name in fnptr").0.clone()),
                                PtrableBaseType::hir_convert(&na.ty)?
                            )))
                            .collect::<Result<Vec<_>, _>>()?,
                        ret: match output {
                            ::syn::ReturnType::Default => None,
                            ::syn::ReturnType::Type(_, t) => Some(Box::new(PtrableBaseType::hir_convert(&**t)?)),
                        }
                    }),
                    x => Err(std::io::Error::other(format!(
                        "invalid HIR type args in path tail: `{}`",
                        ::quote::ToTokens::to_token_stream(x)
                    )))
                },
                x => Err(std::io::Error::other(format!(
                    "invalid HIR path segments: `{}`",
                    ::quote::ToTokens::to_token_stream(x)
                )))
            },
            _ => PtrableBaseType::hir_convert(&hir_ty).map(Self::PtrableBase)
        }
    }
}
impl PtrableBaseType {
    fn hir_convert(hir_ty: &::syn::Type) -> std::io::Result<Self> {
        match hir_ty {
            ::syn::Type::Ptr(::syn::TypePtr { mutability, elem, .. }) => match &**elem {
                ::syn::Type::Ptr(::syn::TypePtr { mutability: muti, elem, .. }) => Ok(Self::DoublePtr {
                    muto: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    muti: matches!(muti, ::syn::PointerMutability::Mut(_)),
                    elem: BaseType::hir_convert(&**elem)?,
                }),
                _ => Ok(Self::SinglePtr {
                    mutable: matches!(mutability, ::syn::PointerMutability::Mut(_)),
                    elem: BaseType::hir_convert(&**elem)?,
                })
            },
            _ => BaseType::hir_convert(hir_ty).map(Self::Base)
        }
    }
}
impl BaseType {
    fn hir_convert(hir_ty: &::syn::Type) -> std::io::Result<Self> {
        macro_rules! type_eq {
            ($t:ident, $ty:ty) => {{
                let t: ::syn::Type = ::syn::parse_quote!($ty); $t == &t
            }};
        }
        if type_eq!(hir_ty, ::core::ffi::c_int) {
            Ok(Self::CInt)
        } else if type_eq!(hir_ty, ::core::ffi::c_uint) {
            Ok(Self::CUint)
        } else if type_eq!(hir_ty, ::core::ffi::c_void) {
            Ok(Self::CVoid)
        } else {
            let ::syn::Type::Path(::syn::TypePath { path, .. }) = hir_ty else {
                return Err(std::io::Error::other(format!(
                    "unexpected HIR type for BaseType: `{}`",
                    ::quote::ToTokens::to_token_stream(&hir_ty)
                )));
            };
            let mut path = path.segments.iter();
            let name = {
                let last = path.next_back().unwrap();
                matches!(last.arguments, ::syn::PathArguments::None)
                    .then_some(Ident::hir_convert(last.ident.clone()))
                    .ok_or_else(|| std::io::Error::other(format!(
                        "invalid HIR path tail as identifier: `{}`",
                        ::quote::ToTokens::to_token_stream(last)
                    )))?
            };
            let path = path
                .map(|s| Ident::hir_convert(s.ident.clone()))
                .collect();
            Ok(Self::Normal { path, name })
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

pub struct Derive {
    traits: Vec<Ident>,
}
impl Derive {
    fn hir_extract(attrs: &[::syn::Attribute]) -> Option<Self> {
        let trait_names_ts = attrs
            .iter()
            .find_map(|a| a
                .meta
                .require_list()
                .ok()
                .and_then(|ls| (ls.path == ::syn::parse_quote!(derive)).then_some(&ls.tokens))
            )?;
        trait_names_ts
            .to_string()
            .split(',')
            .map(|s| ::syn::parse_str::<::syn::Ident>(s).map(Ident::hir_convert).ok())
            .collect::<Option<Vec<Ident>>>()
            .map(|traits| Self { traits })
    }
}
impl std::fmt::Display for Derive {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "#[derive({})]", self.traits.iter().map(|i| &**i).collect::<Vec<_>>().join(", "))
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
impl Expr {
    pub unsafe fn new_unchecked(raw: impl Into<String>) -> Self {
        Self(raw.into())
    }

    pub fn hir_convert(hir_expr: ::syn::Expr) -> Self {
        use ::quote::ToTokens;
        // SAFETY: ::syn::Expr becomes a valid Rust expression string.
        unsafe { Self::new_unchecked(hir_expr.into_token_stream().to_string()) }
    }
}
impl std::ops::Deref for Expr {
    type Target = str;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
impl std::ops::DerefMut for Expr {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}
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
impl StructField {
    fn hir_collect(hir_field: ::syn::FieldsNamed) -> std::io::Result<Vec<Self>> {
        hir_field
            .named
            .into_iter()
            .map(|f| Ok(Self {
                doc: Doc::hir_extract(&f.attrs),
                vis: Vis::hir_convert(f.vis),
                name: Ident::hir_convert(f.ident.unwrap()),
                ty: Type::hir_convert(f.ty)?,
            }))
            .collect()
    }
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
    PubSuper,
    Private,
}
impl Vis {
    fn hir_convert(hir_vis: ::syn::Visibility) -> Self {
        match hir_vis {
            ::syn::Visibility::Public(_) => Self::Pub,
            ::syn::Visibility::Inherited => Self::Private,
            ::syn::Visibility::Restricted(x) => match x.path.get_ident().map(::syn::Ident::to_string).as_deref() {
                Some("crate") => Self::PubCrate,
                Some("super") => Self::PubSuper,
                x => panic!("invalid HIR visibility format: `pub({})`", x.unwrap_or(""))
            }
        }
    }
}
impl std::fmt::Display for Vis {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Pub => "pub",
            Self::PubCrate => "pub(crate)",
            Self::PubSuper => "pub(super)",
            Self::Private => "",
        })
    }
}

pub struct EnumVariant {
    pub doc: Option<Doc>,
    pub name: Ident,
    pub repr: ::core::ffi::c_int,
}
impl EnumVariant {
    fn hir_collect_for(
        hir_target_ident: &::syn::Ident,
        hir_variants_impl: ::syn::ItemImpl,
    ) -> std::io::Result<Vec<Self>> {
        use ::quote::ToTokens;

        if *hir_variants_impl.self_ty != ::syn::parse2(hir_target_ident.to_token_stream())
            .map_err(|_| std::io::Error::other(format!("invalid HIR impl target: `{hir_target_ident}`")))?
        {
            return Err(std::io::Error::other(format!(
                "EnumVariant target type mismatch: `{hir_target_ident}` vs `{}`",
                hir_variants_impl.self_ty.to_token_stream()
            )));
        } else if let Some(trait_) = &hir_variants_impl.trait_ {
            return Err(std::io::Error::other(format!(
                "EnumVariant impl is unexpectedly a trait impl: `{}`",
                trait_.0.to_token_stream()
            )));
        }

        let mut variants = Vec::with_capacity(hir_variants_impl.items.len());
        for v in hir_variants_impl.items {
            if let ::syn::ImplItem::Const(c) = v && !c.ident.to_string().starts_with("mjN") {
                if c.ty != *hir_variants_impl.self_ty {
                    return Err(std::io::Error::other(format!(
                        "unexpected associated const in `impl {hir_target_ident}`: `{}`",
                        c.to_token_stream()
                    )));
                }
                variants.push(Self {
                    doc: Doc::hir_extract(&c.attrs),
                    name: Ident::hir_convert(c.ident),
                    repr: match c.expr {
                        ::syn::Expr::Call(::syn::ExprCall {
                            func,
                            args,
                            ..
                        }) if func.to_token_stream().to_string() == c.ty.to_token_stream().to_string()
                            && args.len() == 1 => {
                            match args.into_iter().next() {
                                Some(::syn::Expr::Lit(::syn::ExprLit { lit: ::syn::Lit::Int(x), .. }))
                                    => x.base10_parse::<::core::ffi::c_int>().unwrap(),
                                Some(::syn::Expr::Unary(::syn::ExprUnary {
                                    op: ::syn::UnOp::Neg(_),
                                    expr,
                                    ..
                                })) => match *expr {
                                    ::syn::Expr::Lit(::syn::ExprLit { lit: ::syn::Lit::Int(x), .. })
                                        => -x.base10_parse::<::core::ffi::c_int>().unwrap(),
                                    _ => return Err(std::io::Error::other(format!(
                                        ""
                                    )))
                                }
                                _ => return Err(std::io::Error::other(format!(
                                    ""
                                )))
                            }
                        },
                        x => return Err(std::io::Error::other(format!(
                            "unexpected associated const value: `{}`",
                            x.to_token_stream()
                        )))
                    }

                });
            }
        }
        Ok(variants)
    }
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
    pub fn hir_convert(hir: crate::hir::Hir) -> std::io::Result<Self> {
        let mut parsing_stack = Vec::new();
        hir.into_iter()
            .map(|i| MirItem::hir_collect_with(&mut parsing_stack, i))
            .collect::<std::io::Result<Vec<Vec<_>>>>()
            .map(|vv| Self(vv.into_iter().flatten().collect()))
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

impl MirItem {
    fn hir_collect_with(parsing_stack: &mut Vec<::syn::Item>, hir_item: ::syn::Item) -> std::io::Result<Vec<Self>> {
        use ::quote::ToTokens;

        let pop_impl_t = |t: &::syn::Ident, stack: &mut Vec<syn::Item>| -> std::io::Result<::syn::ItemImpl> {
            match stack.pop() {
                Some(::syn::Item::Impl(i)) if 
                    i.trait_.is_none() &&
                    i.self_ty.to_token_stream().to_string() == t.to_string()
                => Ok(i),
                _ => Err(std::io::Error::other(format!("expected `impl {t} {{ ... }}`"))),
            }
        };
        let pop_impl_trait_for_t = |
            trait_name: &str,
            t: &::syn::Ident,
            stack: &mut Vec<syn::Item>
        | -> std::io::Result<::syn::ItemImpl> {
            match stack.pop() {
                Some(::syn::Item::Impl(i)) if 
                    i.trait_.as_ref().is_some_and(|(p, _)| p.segments.last().unwrap().ident == trait_name) &&
                    i.self_ty.to_token_stream().to_string() == t.to_string()
                => Ok(i),
                _ => Err(std::io::Error::other(format!("expected `impl {trait_name} for {t} {{ ... }}`"))),
            }
        };

        match hir_item {
            ::syn::Item::Const(x) => Ok(vec![Self::Const {
                doc: Doc::hir_extract(&x.attrs),
                name: Ident::hir_convert(x.ident),
                ty: Type::hir_convert(*x.ty)?,
                value: Expr::hir_convert(*x.expr),
            }]),
            ::syn::Item::Type(x) => Ok(vec![Self::TypeAlias {
                doc: Doc::hir_extract(&x.attrs),
                name: Ident::hir_convert(x.ident),
                original_type: Type::hir_convert(*x.ty)?,
            }]),
            ::syn::Item::Struct(x) if let ::syn::Fields::Named(f) = x.fields.clone() => Ok(vec![Self::Struct {
                doc: Doc::hir_extract(&x.attrs),
                derive: Derive::hir_extract(&x.attrs),
                name: Ident::hir_convert(x.ident),
                fields: StructField::hir_collect(f)?,
            }]),
            ::syn::Item::Struct(x) if let ::syn::Fields::Unnamed(f) = x.fields.clone() => Ok(vec![Self::Enum {
                doc: Doc::hir_extract(&x.attrs),
                derive: Derive::hir_extract(&x.attrs),
                internal_type: Type::hir_convert(f.unnamed.into_iter().next().unwrap().ty)?,
                bitflag_impls: parsing_stack
                    .last()
                    .is_some_and(|l| matches!(l, ::syn::Item::Impl(::syn::ItemImpl { trait_: Some(_), .. })))
                    .then(|| std::io::Result::Ok(Box::new([
                        pop_impl_trait_for_t("BitAndAssign", &x.ident, parsing_stack)?.to_token_stream().to_string(),
                        pop_impl_trait_for_t("BitAnd", &x.ident, parsing_stack)?.to_token_stream().to_string(),
                        pop_impl_trait_for_t("BitSubAssign", &x.ident, parsing_stack)?.to_token_stream().to_string(),
                        pop_impl_trait_for_t("BitSub", &x.ident, parsing_stack)?.to_token_stream().to_string(),
                    ])))
                    .transpose()?,
                variants: EnumVariant::hir_collect_for(
                    &x.ident,
                    pop_impl_t(&x.ident, parsing_stack)?
                )?,
                name: Ident::hir_convert(x.ident),
            }]),
            ::syn::Item::Union(x) => Ok(vec![Self::Union {
                doc: Doc::hir_extract(&x.attrs),
                derive: Derive::hir_extract(&x.attrs),
                name: Ident::hir_convert(x.ident),
                fields: StructField::hir_collect(x.fields)?,
            }]),
            ::syn::Item::ForeignMod(x) if x.unsafety.is_some() && x.abi.name.as_ref().is_some_and(|n| n.value() == "C")
                => x.items.into_iter().map(|x| match x {
                    ::syn::ForeignItem::Static(s) => Ok(Self::ExternStatic {
                        doc: Doc::hir_extract(&s.attrs),
                        name: Ident::hir_convert(s.ident),
                        ty: Type::hir_convert(*s.ty)?,
                    }),
                    ::syn::ForeignItem::Fn(f) => Ok(Self::ExternFn {
                        doc: Doc::hir_extract(&f.attrs),
                        name: Ident::hir_convert(f.sig.ident),
                        args: f.sig.inputs.into_iter()
                            .map(|i| match i {
                                ::syn::FnArg::Typed(::syn::PatType { pat, ty, .. }) => match *pat {
                                    ::syn::Pat::Ident(::syn::PatIdent { ident, .. }) => Ok((
                                        Ident::hir_convert(ident),
                                        Type::hir_convert(*ty)?
                                    )),
                                    x => Err(std::io::Error::other(format!("unexpected HIR foreign fn input: `{}`", x.to_token_stream())))
                                }
                                ::syn::FnArg::Receiver(x) => Err(std::io::Error::other(format!("unexpected receiver in HIR foreign fn: `{}`", x.to_token_stream())))
                            })
                            .collect::<Result<Vec<_>, _>>()?,
                        ret: match f.sig.output {
                            ::syn::ReturnType::Default => None,
                            ::syn::ReturnType::Type(_, t) => Some(Type::hir_convert(*t)?),
                        },
                    }),
                    x => Err(std::io::Error::other(format!("unexpected HIR foreign item: `{}`", x.to_token_stream())))
                }).collect::<Result<Vec<_>, _>>(),
            x => {
                parsing_stack.push(x);
                Ok(vec![])
            }
        }
    }
}
