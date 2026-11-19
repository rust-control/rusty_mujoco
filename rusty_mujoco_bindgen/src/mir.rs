pub struct Mir(Vec<Item>);

pub enum Item {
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
        derives: Option<Vec<Type>>,
        name: Ident,
        fields: Vec<StructField>,
    },
    Enum {
        doc: Option<Doc>,
        derives: Option<Vec<Type>>,
        name: Ident,
        internal_type: Type,
        variants: Vec<EnumVariant>,
        bitflag_impls: Option<[String; 4]>,
    },
    Union {
        doc: Option<Doc>,
        derives: Option<Vec<Type>>,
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
}

pub struct Ident(String);
impl Ident {
    fn new(raw: impl Into<String>) -> Option<Self> {
        let raw = raw.into();
        raw.chars()
            .all(|c| matches!(c, 'a'..='z' | 'A'..='Z' | '_'))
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

pub enum Type {
    SingleArray { elem: PtrableBaseType, len: usize },
    DoubleArray { elem: PtrableBaseType, leni: usize, leno: usize },
    PtrOfArray { mutable: bool, elem: PtrableBaseType, len: usize },
    OptionFnPtr {
        doc: Option<Doc>,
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
                        attrs,
                        inputs,
                        output,
                        ..
                    })) => Some(Self::OptionFnPtr {
                        doc: Doc::hir_extract(&attrs),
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

pub struct Doc {
    text: String,
    slicelen_note: Option<SliceLenNote>,
    nullable_note: Option<NullableNote>,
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
        let slice_size_note = SliceLenNote::extract(&text);
        let nullable_note = NullableNote::extract(&text);
        Some(Self { text, slicelen_note: slice_size_note, nullable_note })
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
    fields: Vec<Ident>,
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

pub struct StructField {
    doc: Option<Doc>,
    name: Ident,
    ty: Type,
}

pub struct EnumVariant {
    doc: Option<Doc>,
    name: Ident,
    repr: ::core::ffi::c_int,
}

