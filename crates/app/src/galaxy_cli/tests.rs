use super::*;

fn args(s: &[&str]) -> Vec<String> {
    s.iter().map(|s| s.to_string()).collect()
}

fn verb(s: &[&str]) -> GalaxyArgs {
    parse_args(&args(s)).unwrap().verb
}

#[test]
fn parses_the_documented_grammar() {
    assert_eq!(
        verb(&["sector", "g:610000000041/m_dwarf/0"]),
        GalaxyArgs::Sector {
            address: "g:610000000041/m_dwarf/0".into()
        }
    );
    assert_eq!(
        verb(&["sky"]),
        GalaxyArgs::Sky {
            observer: None,
            mag: 6.5,
            top: 20,
            atlas: None
        }
    );
    // `--catalog` anywhere after the verb; default when absent.
    assert_eq!(
        parse_args(&args(&["sky"])).unwrap().catalog,
        CatalogArg::Default
    );
    assert_eq!(
        parse_args(&args(&["sky", "--catalog", "none", "--mag", "7"])).unwrap(),
        GalaxyCommand {
            catalog: CatalogArg::None,
            verb: GalaxyArgs::Sky {
                observer: None,
                mag: 7.0,
                top: 20,
                atlas: None
            }
        }
    );
    assert_eq!(
        parse_args(&args(&[
            "--catalog",
            "x.ron",
            "sector",
            "g:610000000041/m_dwarf/0"
        ]))
        .unwrap()
        .catalog,
        CatalogArg::File(PathBuf::from("x.ron"))
    );
    assert_eq!(
        verb(&[
            "sky",
            "--observer",
            "1,2,3",
            "--mag",
            "9",
            "--top",
            "5",
            "--atlas",
            "a.pgm"
        ]),
        GalaxyArgs::Sky {
            observer: Some([1.0, 2.0, 3.0]),
            mag: 9.0,
            top: 5,
            atlas: Some(PathBuf::from("a.pgm"))
        }
    );
    assert_eq!(
        verb(&["star", "g:610000000041/f_star/0", "--out", "s.ron"]),
        GalaxyArgs::Star {
            address: "g:610000000041/f_star/0".into(),
            out: Some(PathBuf::from("s.ron"))
        }
    );
}

#[test]
fn bad_args_are_usage_errors() {
    for bad in [
        vec![],
        vec!["fly"],
        vec!["sector"],
        vec!["sector", "a", "b"],
        vec!["sky", "--mag"],
        vec!["sky", "--observer", "1,2"],
        vec!["sky", "--bogus"],
        vec!["star"],
        vec!["star", "a", "--out"],
        vec!["sky", "--catalog"],
        vec!["sky", "--catalog", "none", "--catalog", "none"],
    ] {
        assert!(parse_args(&args(&bad)).is_err(), "{bad:?}");
    }
    assert_eq!(run(&args(&["nope"])), 2);
    assert_eq!(run(&args(&["star", "g:bad", "--catalog", "none"])), 1);
    assert_eq!(run(&args(&["sector", "zzz", "--catalog", "none"])), 1);
    // The default document does not resolve from the crate dir (tests'
    // CWD) — loud, exit 1 (WI 1138 plan C.2); an explicit missing path too.
    assert_eq!(run(&args(&["sky", "--top", "1"])), 1);
    assert_eq!(
        run(&args(&[
            "sky",
            "--top",
            "1",
            "--catalog",
            "nope/missing.ron"
        ])),
        1
    );
    // `--catalog none`: the procedural sky lists, a catalog address refuses.
    assert_eq!(run(&args(&["sky", "--top", "1", "--catalog", "none"])), 0);
    let shipped = crate::catalog_arg::tests::shipped_path();
    let shipped_s = shipped.to_str().unwrap();
    // A catalog address: Sirius prints (sky-only recipe refusal is not an
    // error without --out); an unknown HYG id is; and with `none` it is.
    let sirius = StarCatalog::load_file(&shipped, "hyg")
        .unwrap()
        .pack()
        .unwrap()
        .get(32263)
        .unwrap()
        .address
        .to_string();
    assert_eq!(run(&args(&["star", &sirius, "--catalog", shipped_s])), 0);
    assert_eq!(run(&args(&["star", &sirius, "--catalog", "none"])), 1);
    let unknown = format!("g:{}/hyg/4000000000", &sirius[2..14]);
    assert_eq!(run(&args(&["star", &unknown, "--catalog", shipped_s])), 1);
}
