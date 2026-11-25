mod hir;
mod mir;
mod util;
mod policy;

struct Args {
    target_version: String,
    output_file_path: std::path::PathBuf,
}
impl Args {
    const HELP_MESSAGE: &'static str = "\
        [usage]\n\
        cargo run -p rusty_mujoco_bindgen \
            <target MuJoCo version> \
            <output file path (.rs)>\n\
        \n\
        [defaults]
        target MuJoCo version: (NOT have default)
        output file path: ./rusty_mujoco/src/lib.rs
        \n\
        [example]\n\
        cargo run -p rusty_mujoco_bindgen \"3.11.0\"\n\
        ";

    fn from_raw(raw: std::env::Args) -> std::io::Result<Self> {
        let mut raw = raw.skip(1);
        let target_version = raw
            .next()
            .ok_or_else(|| std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "missing target MuJoCo version (e.g. \"3.11.0\")"
            ))?;
        let output_file_path = raw
            .next()
            .unwrap_or_else(|| String::from("rusty_mujoco/src/lib.rs"))
            .into();
        Ok(Self { target_version, output_file_path })
    }
}

struct ExternalCommands {
    curl: std::process::Command,
    tar: std::process::Command,
    rustfmt: Option<std::process::Command>,
}

impl ExternalCommands {
    fn establish() -> std::io::Result<Self> {
        let find_executable = |name: &str| std::process::Command::new("which")
            .arg(name)
            .output()
            .ok()
            .and_then(|o| o.status.success().then_some(o.stdout))
            .and_then(|o| String::from_utf8(o).ok())
            .map(std::path::PathBuf::from)
            .ok_or_else(|| std::io::Error::new(
                std::io::ErrorKind::NotFound,
                format!("command not found: {name}")
            ));
        Ok(Self {
            curl: find_executable("curl")
                .map(std::process::Command::new)?,
            tar: find_executable("tar")
                .map(std::process::Command::new)?,
            rustfmt: find_executable("rustfmt")
                .map(std::process::Command::new)
                .ok(),
        })
    }
}

struct Binding {
    mir: crate::mir::Mir,
    policies: Vec<Box<dyn BindingPolicy>>,
}
impl std::ops::Deref for Binding {
    type Target = crate::mir::Mir;
    fn deref(&self) -> &Self::Target {
        &self.mir
    }
}
impl std::ops::DerefMut for Binding {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.mir
    }
}

trait BindingPolicy: 'static {
    fn dependencies(&self) -> Vec<std::any::TypeId>;
    fn apply(&self, mir: &mut crate::mir::Mir);
}
impl Binding {
    fn new(mir: crate::mir::Mir) -> Self {
        Self { mir, policies: vec![] }
    }

    fn with_policy(mut self, policy: impl BindingPolicy) -> Self {
        self.policies.push(Box::new(policy));
        self
    }

    fn generate(mut self, file: impl AsRef<std::path::Path>) -> std::io::Result<()> {
        /*
         * Sort policies to resolve dependencies releations.
         * If it's impossible, return Err().
         */
        self.policies.iter().for_each(|p| p.apply(&mut self.mir));
        self.mir.finalize(file)
    }
}

fn main() -> std::io::Result<()> {
    let args = Args::from_raw(std::env::args()).inspect_err(|e| {
        eprintln!("{e}");
        eprintln!("{}", Args::HELP_MESSAGE);
    })?;
    let mut excs = ExternalCommands::establish()?;

    let __cleanup = {
        struct Cleanup<'v> {
            mujoco_version: &'v str,
        }
        impl Drop for Cleanup<'_> {
            fn drop(&mut self) {
                std::fs::remove_file(format!("mujoco-{v}-linux-x86_64.tar.gz", v=self.mujoco_version))
                    .ok();
                std::fs::remove_dir_all(format!("mujoco-{v}", v=self.mujoco_version))
                    .ok();
            }
        }
        Cleanup {
            mujoco_version: &args.target_version
        }
    };

    if !excs
        .curl
        .arg("-OL")
        .arg(format!(
            "https://github.com/google-deepmind/mujoco/releases/download/{v}/mujoco-{v}-linux-x86_64.tar.gz",
            v=&args.target_version
        ))
        .status()?
        .success()
    {
        return Err(std::io::Error::other(format!(
            "[ERROR] MuJoCo version {v} is not found in GitHub Releases (https://github.com/google-deepmind/mujoco/releases)",
            v=&args.target_version
        )));
    }

    if !excs
        .tar
        .arg("-zxvf")
        .arg(format!("mujoco-{v}-linux-x86_64.tar.gz", v=&args.target_version))
        .status()?
        .success()
    {
        return Err(std::io::Error::other(format!(
            "[ERROR] failed to expand MuJoCo {v}'s release tarball",
            v=&args.target_version
        )));
    }

    let hir = crate::hir::Hir::new(
        format!("mujoco-{v}/include", v=&args.target_version),
        crate::hir::HirGenOptions {
            constify_mjn_variants: true,
            heap_structs: &["mjVFS", "mjModel", "mjData", "mjSpec", "mjvScene", "mjrContext"]
        }
    )?;

    let mir = crate::mir::Mir::hir_convert(hir)?;

    Binding::new(mir)
        /*
        .with_policy(...)
        ...
         */
        .generate(&args.output_file_path)?;

    match &mut excs.rustfmt {
        None => eprintln!(
            "[WARNING] skipping formatting of the generated file: command not found: rustfmt"
        ),
        Some(rustfmt) => if !rustfmt
            .arg(&args.output_file_path)
            .status()?
            .success()
        {
            eprintln!(
                "[WARNING] skipping formatting of the generated file: command failed: {cmd} {file}",
                cmd=rustfmt.get_program().to_str().unwrap(),
                file=args.output_file_path.display(),
            );
        }
    }

    Ok(())
}
