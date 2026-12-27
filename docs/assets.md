# Assets from the catalogue

Some of the game's models come from an asset catalogue, a private service that several projects share. Their files are
committed here, so **building and running the game needs neither the service nor its tool.**

| What | Where |
|---|---|
| The assets the game takes | [dev/assets/intent.json](../dev/assets/intent.json) |
| The version taken, with each file's SHA-256 and size | [dev/assets/assets.lock.json](../dev/assets/assets.lock.json) |
| The files | `crates/app/assets/models/<asset>/` |

Today that is one asset, `rover-parts`: the mechanical kit's 22 parts and `manifest.json`, which gives each part's
size, orientation, surface and vertex count. The game's own numbers for a part, such as its mass, strength and mounting
place, are not in it. They are in `crates/app/src/parts.rs`, `crates/sim/src/voxel.rs` and
[content/catalogs/vehicle-parts.ron](../content/catalogs/vehicle-parts.ron).

`dev/check_assets.py` compares the files with the lockfile. The gates and continuous integration run it. A file changed
by hand fails it: change the part at its source instead.

## Taking a new version

This needs access to the catalogue and its tool, `asset-sync`. `<token>` is a reference to the access token, not the
token itself.

```sh
asset-sync resolve --token-ref <token> --intent dev/assets/intent.json --out dev/assets/assets.lock.json
asset-sync sync --token-ref <token> --lock dev/assets/assets.lock.json --dest crates/app/assets/models
dev/check_assets.py
```

- **`not in the lockfile`** names a file the new version no longer has. `sync` deletes nothing, so delete it.
- **An asset taken out of the intent** leaves its folder behind, which the check does not look at. Delete it.
- **If `sync` stops partway,** some files are new and some old. Run it again.
- **If `sync` exits 2,** it could not get some files, or their hashes were wrong. It names them and leaves the old ones.
- **If `sync` exits 3,** the version has been withdrawn, for its licence for instance. The files are written all the
  same; take another version before you commit them.

Then run the gates. The tests stop where a new version needs a decision: a part added or gone, a new size for the
tire, or a truck part that no longer fits its boxes. The [visual tests](visual-tests.md) show what the game now draws.
Commit the lockfile and the files together.
