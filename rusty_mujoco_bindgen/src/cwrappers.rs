/// A same-memory-layout wrapper of `[::core::ffi::c_char; N]`,
/// i.e., null-terminated or `N`-bytes C string with fixed capacity `N` on stack.
#[repr(transparent)]
pub struct CArrayStr<const N: usize>([::core::ffi::c_char; N]);

impl<const N: usize> ::core::default::Default for CArrayStr<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> ::core::str::FromStr for CArrayStr<N> {
    type Err = usize;
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let size = s.len();
        if size <= N {
            let mut this = Self::new();
            for i in 0..size {
                this.0[i] = s.as_bytes()[i] as ::core::ffi::c_char;
            }
            Ok(this)
        } else {
            Err(size)
        }
    }
}

impl<const N: usize> CArrayStr<N> {
    pub const fn new() -> Self {
        Self(['\0' as ::core::ffi::c_char; N])
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.0.iter()
            .position(|&c| c == '\0' as ::core::ffi::c_char)
            .unwrap_or(self.0.len())
    }

    pub fn from_ascii(chars: [char; N]) -> Option<Self> {
        chars.iter()
            .all(char::is_ascii)
            .then(|| Self(chars.map(|c| c as u8 as ::core::ffi::c_char)))
    }

    #[inline]
    pub fn as_bytes(&self) -> &[u8] {
        // SAFETY: Transmuting a slice of `c_char`s to a slice of `u8`s
        // is safe on all supported targets.
        unsafe {
            &*(
                (&raw const self.0[..self.len()])
                    as *const [::core::ffi::c_char]
                    as *const [u8]
            )
        }
    }

    #[inline]
    pub fn to_str(&self) -> Option<&str> {
        ::core::str::from_utf8(self.as_bytes()).ok()
    }
}

/// A same-memory-layout wrapper of `*const ::core::ffi::c_char`,
/// i.e. null-terminated C string.
#[repr(transparent)]
pub struct CPtrStr(*const ::core::ffi::c_char);

impl ::core::default::Default for CPtrStr {
    fn default() -> Self {
        Self::new()
    }
}

impl CPtrStr {
    pub(crate) fn as_ptr(&self) -> *const ::core::ffi::c_char {
        self.0
    }
    pub(crate) fn as_ptr_mut(&self) -> *mut ::core::ffi::c_char {
        self.0.cast_mut()
    }
    pub(crate) fn from_ptr(ptr: *const ::core::ffi::c_char) -> Self {
        Self(ptr)
    }
    pub(crate) fn from_ptr_mut(ptr: *mut ::core::ffi::c_char) -> Self {
        Self(ptr)
    }
}

impl CPtrStr {
    /// An alias of [`Self::null`]
    pub const fn new() -> Self {
        Self::null()
    }

    pub const fn null() -> Self {
        Self(::core::ptr::null())
    }

    pub const fn is_empty(&self) -> bool {
        self.0.is_null()
    }

    #[inline]
    pub fn len(&self) -> usize {
        let (mut p, mut n) = (self.0, 0);
        while !p.is_null() {
            p = unsafe { p.add(1) };
            n += 1;
        }
        n
    }

    #[inline]
    pub fn to_str(&self) -> Option<&str> {
        if self.0.is_null() {
            return None;
        }
        // SAFETY: Transmuting a slice of `c_char`s to a slice of `u8`s
        // is safe on all supported targets.
        let bytes = unsafe {
            &*(
                ::core::slice::from_raw_parts(self.0, self.len())
                    as *const [::core::ffi::c_char]
                    as *const [u8]
            )
        };
        ::core::str::from_utf8(bytes).ok()
    }

    pub fn with<T>(mut s: String, mut f: impl FnMut(Self) -> T) -> Option<T> {
        s.push('\0');
        s.shrink_to_fit();
        let s = ::std::ffi::CString::from_vec_with_nul(s.into_bytes()).ok()?;
        let t = f(Self(s.as_ptr()));
        drop(s);
        Some(t)
    }

    pub fn withn<T, const N: usize>(
        mut s: [String; N],
        mut f: impl FnMut(&[Self; N]) -> T,
    ) -> Option<T> {
        let mut sn = [const { ::core::mem::MaybeUninit::uninit() }; N];
        for i in 0..s.len() {
            let mut s = ::core::mem::take(&mut s[i]);
            s.push('\0');
            s.shrink_to_fit();
            let s = ::std::ffi::CString::from_vec_with_nul(s.into_bytes()).ok()?;
            sn[i].write(Self(s.as_ptr()));
        }
        // SAFETY: If one of `sn` is failed to initialize, `withn` itself return None.
        //         So here `sn` is whole initialized.
        let sn = sn.map(|s| unsafe { s.assume_init() });
        let t = f(&sn);
        drop(sn);
        Some(t)
    }
}

/// A same-memory-layout wrapper of `*const *const ::core::ffi::c_char`.
#[repr(transparent)]
pub struct CPtrStrList(*const CPtrStr);

impl ::core::default::Default for CPtrStrList {
    fn default() -> Self {
        Self::new()
    }
}

impl CPtrStrList {
    pub fn new() -> Self {
        Self(::core::ptr::null())
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_null()
    }

    #[inline]
    pub fn len(&self) -> usize {
        let (mut p, mut n) = (self.0, 0);
        while !p.is_null() {
            p = unsafe { p.add(1) };
            n += 1;
        }
        n
    }

    #[inline]
    pub fn get(&self, index: usize) -> Option<&CPtrStr> {
        // SAFETY: Here `self.0.add(index)` is non-null by the way construction
        (index < self.len()).then(|| unsafe { &*self.0.add(index) })
    }

    pub fn with<T>(i: impl IntoIterator<Item = String>, mut f: impl FnMut(Self) -> T) -> Option<T> {
        let v: Vec<::std::ffi::CString> = i
            .into_iter()
            .map(|mut s| {
                s.push('\0');
                ::std::ffi::CString::from_vec_with_nul(s.into_bytes()).ok()
            })
            .collect::<Option<Vec<::std::ffi::CString>>>()?;
        let v: Vec<CPtrStr> = {
            let mut u = Vec::with_capacity(v.len());
            for s in v {
                u.push(CPtrStr(s.as_ptr()));
            }
            u.push(CPtrStr::null());
            u.shrink_to_fit();
            u
        };
        let t = f(Self(v.as_ptr()));
        drop(v);
        Some(t)
    }
}

/// A same-memory-layout wrapper of `::core::option::Option<unsafe extern "C" fn() -> T>`.
pub struct CFn0Ptr<T>(::core::option::Option<unsafe extern "C" fn() -> T>);
/// A same-memory-layout wrapper of `::core::option::Option<unsafe extern "C" fn(A) -> T>`.
pub struct CFn1Ptr<A, T>(::core::option::Option<unsafe extern "C" fn(A) -> T>);
/// A same-memory-layout wrapper of `::core::option::Option<unsafe extern "C" fn(A, B) -> T>`.
pub struct CFn2Ptr<A, B, T>(::core::option::Option<unsafe extern "C" fn(A, B) -> T>);
/// A same-memory-layout wrapper of `::core::option::Option<unsafe extern "C" fn(A, B, C) -> T>`.
pub struct CFn3Ptr<A, B, C, T>(::core::option::Option<unsafe extern "C" fn(A, B, C) -> T>);

impl<T> CFn0Ptr<T> {
    /// `Err(())` if internal function pointer is null.
    pub fn call(&self) -> ::core::result::Result<T, ()> {
        self.0
            .as_ref()
            .map(|f| unsafe { f() })
            .ok_or(())
    }
}
impl<A, T> CFn1Ptr<A, T> {
    /// `Err(())` if internal function pointer is null.
    pub fn call(&self, arg: A) -> ::core::result::Result<T, ()> {
        self.0
            .as_ref()
            .map(|f| unsafe { f(arg) })
            .ok_or(())
    }
}
impl<A, B, T> CFn2Ptr<A, B, T> {
    /// `Err(())` if internal function pointer is null.
    pub fn call(&self, arg1: A, arg2: B) -> ::core::result::Result<T, ()> {
        self.0
            .as_ref()
            .map(|f| unsafe { f(arg1, arg2) })
            .ok_or(())
    }
}
impl<A, B, C, T> CFn3Ptr<A, B, C, T> {
    /// `Err(())` if internal function pointer is null.
    pub fn call(&self, arg1: A, arg2: B, arg3: C) -> ::core::result::Result<T, ()> {
        self.0
            .as_ref()
            .map(|f| unsafe { f(arg1, arg2, arg3) })
            .ok_or(())
    }
}
