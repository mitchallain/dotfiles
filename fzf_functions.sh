#!/bin/bash
# fzf_functions.sh
# bash functions using the fzf fuzzy finder

if [ ! -x "$(command -v fzf)" ]; then
    return
fi

# ripgrep is a search tool written in rust that is FAST
# https://blog.burntsushi.net/ripgrep/
if [ -x "$(command -v rg)" ]; then
    if [ -r "$HOME/.config/.rgignore" ]; then
        export FZF_DEFAULT_COMMAND="rg -i --files --no-ignore-vcs --hidden --ignore-file ~/.config/.rgignore"
    else
        export FZF_DEFAULT_COMMAND="rg -i --files --no-ignore-vcs --hidden --glob !**/.git/*"
    fi
elif [[ "$OSTYPE" == "linux-gnu"* ]]; then
    # find -L does not seem to work on macOS
    export FZF_DEFAULT_COMMAND="find -L"
fi

export FZF_DEFAULT_OPTS="--bind ctrl-u:preview-half-page-up,ctrl-d:preview-half-page-down"

# fwifi
# -----
# fuzzy wifi switcher using nmcli
fwifi () {
    local ssid
    ssid=$(
    nmcli -f 'bssid,signal,bars,freq,ssid' --color yes device wifi |
        fzf \
        --with-nth=1.. \
        --ansi \
        --height=40% \
        --reverse \
        --cycle \
        --inline-info \
        --header-lines=1 \
        | awk '{print $1}' ) || return
            [[ -z "$ssid" ]] && return
            nmcli -a device wifi connect "$ssid"
}

# fuzzy nmcli connection switcher
# note indexing from end due to spaces in connection names
fconns () {
    local conn
    conn=$(
    nmcli --color yes c s |
        fzf \
        --with-nth=1.. \
        --ansi \
        --height=40% \
        --cycle \
        --inline-info \
        --header-lines=1 \
        | awk '{print $(NF-2)}' ) || return
            [[ -z "$conn" ]] && return
            # echo $conn
            nmcli c u "$conn"
}

# fuzzy search all bash functions
# getting pretty meta bruh
# never could get preview of function source working
# see https://github.com/junegunn/fzf/issues/1337
fwhich () {
    bashfn=$(
    typeset -F |
        fzf \
        --with-nth=3 \
        --preview 'source ~/.bashrc; declare -f {3}' \
        | awk '{print $3}' ) || return
            which "$bashfn"
}

# create new tmux session or switch to existing one with fzf
# works from within tmux too
# Args:
#    $1: (optional) if given and names an existing session, switch to that
#        session, else create it
tm() {
    [[ -n "$TMUX" ]] && change="switch-client" || change="attach-session"
    if [ "$1" ]; then
        tmux "$change" -t "$1" 2>/dev/null || (tmux new-session -d -s "$1" \
            && tmux "$change" -t "$1"); return
    fi
    session=$(tmux list-sessions -F "#{session_name}" 2>/dev/null | fzf --exit-0) \
        &&  tmux "$change" -t "$session" || echo "No sessions found."
}


# FUZZY GIT
# --------------
# https://github.com/wfxr/forgit
#
# (gbd) Interactive git branch -D <branch> selector
# (gbl) Interactive git blame selector
# (gcb) Interactive git checkout <branch> selector
# (gcf) Interactive git checkout <file> selector
# (gclean) Interactive git clean selector
# (gco) Interactive git checkout <commit> selector
# (gcp) Interactive git cherry-pick selector
# (gct) Interactive git checkout <tag> selector
# (gd)  Interactive git diff viewer
# (grb) Interactive git rebase -i selector
# (grc) Interactive git revert <commit> selector
# (grh) Interactive git reset HEAD <file> selector
# (gsp) Interactive git stash push selector
# (gss) Interactive git stash viewer

[ -f ~/.forgit/forgit.plugin.zsh ] && source ~/.forgit/forgit.plugin.zsh

# fbr              : checkout git branch (including remote branches),
#                  : sorted by most recent commit, limit 30 last branches
# -----------------:-----------------------------------------------------------------
fbr() {
  local branches branch
  branches=$(git for-each-ref --count=30 --sort=-committerdate refs/ --format="%(refname:short)") &&
  branch=$(echo "$branches" |
           fzf-tmux -d $(( 2 + $(wc -l <<< "$branches") )) +m) &&
  git checkout "$(echo "$branch" | sed "s/.* //" | sed "s#remotes/[^/]*/##")"
}

# fco              : checkout git branch/tag
# -----------------:-----------------------------------------------------------------
fco() {
  local tags branches target
  branches=$(
  git --no-pager branch --all \
    --format="%(if)%(HEAD)%(then)%(else)%(if:equals=HEAD)%(refname:strip=3)%(then)%(else)%1B[0;34;1mbranch%09%1B[m%(refname:short)%(end)%(end)" \
    | sed '/^$/d') || return
  tags=$(
  git --no-pager tag | awk '{print "\x1b[35;1mtag\x1b[m\t" $1}') || return
  target=$(
  (echo "$branches"; echo "$tags") |
    fzf --no-hscroll --no-multi -n 2 \
    --ansi) || return
  git checkout $(awk '{print $2}' <<<"$target" )
}

# fsco              : checkout git branch/tag with autostash
# -----------------:-----------------------------------------------------------------
fsco() {
  local tags branches target
  branches=$(
  git --no-pager branch --all \
    --format="%(if)%(HEAD)%(then)%(else)%(if:equals=HEAD)%(refname:strip=3)%(then)%(else)%1B[0;34;1mbranch%09%1B[m%(refname:short)%(end)%(end)" \
    | sed '/^$/d') || return
  tags=$(
  git --no-pager tag | awk '{print "\x1b[35;1mtag\x1b[m\t" $1}') || return
  target=$(
  (echo "$branches"; echo "$tags") |
    fzf --no-hscroll --no-multi -n 2 \
    --ansi) || return
  # if uncommitted work
  if [[ $(git status --porcelain) ]]; then
    git stash --untracked
    git checkout $(awk '{print $2}' <<<"$target" )
    git stash pop
  else
    git checkout $(awk '{print $2}' <<<"$target" )
  fi

}

# fco_preview      : checkout git branch/tag, with a preview showing the commits
#                  : between the tag/branch and HEAD
# -----------------:-----------------------------------------------------------------
fco_preview() {
  local tags branches target
  branches=$(
  git --no-pager branch --all \
    --format="%(if)%(HEAD)%(then)%(else)%(if:equals=HEAD)%(refname:strip=3)%(then)%(else)%1B[0;34;1mbranch%09%1B[m%(refname:short)%(end)%(end)" \
    | sed '/^$/d') || return
  tags=$(
  git --no-pager tag | awk '{print "\x1b[35;1mtag\x1b[m\t" $1}') || return
  target=$(
  (echo "$branches"; echo "$tags") |
    fzf --no-hscroll --no-multi -n 2 \
    --ansi --preview="git --no-pager log -150 --pretty=format:%s '..{2}'") || return
  git checkout $(awk '{print $2}' <<<"$target" )
}

# fshow            : git commit browser
# -----------------:-----------------------------------------------------------------
fshow() {
  git log --graph --color=always \
    --format="%C(auto)%h%d %s %C(black)%C(bold)%cr" "$@" |
    fzf --ansi --no-sort --reverse --tiebreak=index --bind=ctrl-s:toggle-sort \
    --bind "ctrl-m:execute:
  (grep -o '[a-f0-9]\{7\}' | head -1 |
    xargs -I % sh -c 'git show --color=always % | less -R') << 'FZF-EOF'
  {}
  FZF-EOF"
}

_gitLogLineToHash="echo {} | grep -o '[a-f0-9]\{7,\}' | head -1"
_viewGitLogLine="$_gitLogLineToHash | xargs -I % sh -c 'if command -v delta >/dev/null 2>&1; then git show --color=always % | delta --paging=never; elif command -v diff-so-fancy >/dev/null 2>&1; then git show --color=always % | diff-so-fancy; else git show --color=always %; fi'"

# fcoc_preview     : checkout git commit with previews
# -----------------:-----------------------------------------------------------------
fcoc_preview() {
  local commit
  commit=$( git log --color=always --format="%C(auto)%h%d %s %C(black)%C(bold)%cr %C(auto)%an" "$@" |
    fzf --no-sort --reverse --tiebreak=index --no-multi \
    --ansi --preview="$_viewGitLogLine" ) &&
    git checkout "$(echo "$commit" | sed "s/ .*//")"
}

# fcommit          : browse commits and return the shortened sha1
fcommit() {
  git log --color=always --format="%C(auto)%h%d %s %C(black)%C(bold)%cr %C(auto)%an" "$@" |
    fzf --no-sort --reverse --tiebreak=index --no-multi \
    --ansi --preview="$_viewGitLogLine" | sed "s/ .*//"
}

# fshow_preview - git commit browser with previews
# -----------------:-----------------------------------------------------------------
fshow_preview() {
  git log --color=always --format="%C(auto)%h%d %s %C(black)%C(bold)%cr %C(auto)%an" "$@" |
    fzf --no-sort --reverse --tiebreak=index --no-multi \
    --ansi --preview="$_viewGitLogLine" \
    --header "enter to view, alt-y to copy hash" \
    --bind "enter:execute:$_viewGitLogLine   | less -R" \
    --bind "alt-y:execute:$_gitLogLineToHash | xclip"
}

# ---------------------
# FUZZY CHROME
# ---------------------

# fbook - fuzzy browse chrome bookmarks
if [ -x "$HOME/bin/fbook.rb" ]; then
    alias fbook="$HOME/bin/fbook.rb"
fi

# fuzzy global man page search
fman() {
    man -k . | fzf --prompt='Man> ' | awk '{print $1}' | xargs -r man
}

# fuzzy full-text search current directory and open in editor
fthis() {
    local cmd="nvim"
    ag --nobreak --noheading . | fzf -m --delimiter=":" --preview "set -x && cat -n {1}" | cut -d':' -f1-2 | xargs -d '\n' $cmd
}

# find-in-file - usage: fif <searchTerm>
fif() {
    if [ ! "$#" -gt 0 ]; then echo "Need a string to search for!"; return 1; fi
    rg --files-with-matches --no-messages "$1" | fzf --preview "highlight -O ansi -l {} 2> /dev/null | rg --colors 'match:bg:yellow' --ignore-case --pretty --context 10 '$1' || rg --ignore-case --pretty --context 10 '$1' {}"
}

# fuzzy search list of processes owned by current user and SIGKILL selections
# Args:
#     $1: signal to send to selected processes (default: 9/SIGKILL)
fkill() {
    local pid
    if [ "$UID" != "0" ]; then
        pid=$(ps -f -u $UID | sed 1d | fzf -m | awk '{print $2}')
    else
        pid=$(ps -ef | sed 1d | fzf -m | awk '{print $2}')
    fi

    if [ "x$pid" != "x" ]
    then
        echo "$pid" | xargs kill "-${1:-9}"
    fi
}

# fuzzy grep open via ag with line number
fvim() {
    local file
    local line

    read -r file line <<<"$(ag --nobreak --noheading $@ | fzf -0 -1 | awk -F: '{print $1, $2}')"

    if [[ -n $file ]]
    then
        vim "$file" +"$line"
    fi
}


# ---------------------
# FUZZY ROS
# ---------------------

frostopic() {
    local topic
    topic=$(rostopic list | fzf --preview "rostopic info {}")
    [[ -z "$topic" ]] && return
    echo "rostopic echo $* $topic"
    rostopic echo "$@" "$topic"
}

frosnode() {
  local node
  node=$(rosnode list | fzf --preview "rosnode info -q {}")
  [[ -z "$node" ]] && return
  echo "rosnode info -q $* $node"
  rosnode info -q "$@" "$node"
}

frospack() {
  local pack
  pack=$(rospack list | fzf --preview "cat {2}/package.xml" | awk '{print $2}')
  [[ -z "$pack" ]] && return
  echo "cd $pack"
  cd "$pack" || return 1
}

frosparam() {
  local param
  param=$(rosparam list | fzf --preview "rosparam get {}")
  [[ -z "$param" ]] && return
  echo "rosparam get $param"
  rosparam get "$param"
}

