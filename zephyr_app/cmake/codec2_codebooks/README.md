# Codec2 speech codebooks

Generated from the pinned `codec2` submodule for the 1600 and 3200 modes.
From the repository root, run the following with Bash.

```bash
generator=$(mktemp)
cc -O2 codec2/src/generate_codebook.c -lm -o "$generator"
"$generator" lsp_cb codec2/src/codebook/lsp{1,2,3,4,5,6,7,8,9,10}.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/lsp.c
"$generator" lsp_cbd codec2/src/codebook/dlsp{1,2,3,4,5,6,7,8,9,10}.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/dlsp.c
rm "$generator"
```
