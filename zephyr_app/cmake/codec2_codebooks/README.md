# Codec2 speech codebooks

Generated from the pinned `codec2` submodule for the 1600 and 3200 modes
and the 700C loopback profiles.
From the repository root, run the following with Bash.

```bash
generator=$(mktemp)
cc -O2 codec2/src/generate_codebook.c -lm -o "$generator"
"$generator" lsp_cb codec2/src/codebook/lsp{1,2,3,4,5,6,7,8,9,10}.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/lsp.c
"$generator" lsp_cbd codec2/src/codebook/dlsp{1,2,3,4,5,6,7,8,9,10}.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/dlsp.c
"$generator" newamp1vq_cb codec2/src/codebook/train_120_{1,2}.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/newamp1.c
"$generator" newamp1_energy_cb codec2/src/codebook/newamp1_energy_q.txt | sed 's/[[:blank:]]*$//' \
    > zephyr_app/cmake/codec2_codebooks/newamp1_energy.c
rm "$generator"
```
