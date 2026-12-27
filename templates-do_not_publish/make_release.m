% Builds the release zip from the last commit, leaving out ignored, untracked and '-do_not_publish' files
clear
clc

disp('======== RELEASE LOG ========')
repo = fileparts(fileparts(mfilename('fullpath')));
git = sprintf('git -C "%s" ', repo);

% Check that the last commit is what should be released
[failed, changes] = system([git 'status --porcelain']);
assert(~failed, 'Git could not read the repository: %s', changes);
assert(isempty(strtrim(changes)), 'Commit or discard these changes first:\n%s', changes);

info = load(fullfile(repo, 'info.mat'));
version = regexprep(info.metadata.version, '^v', '');
name = ['autobargesim-v' version];
[~, tag] = system([git 'tag --list v' version]);
assert(isempty(strtrim(tag)), 'v%s is already released. Set a new version with absim_updatever and commit info.mat.', version);

[~, commit] = system([git 'log -1 --format="%h %s"']);
fprintf('Version: %s\nCommit: %s\n', version, strtrim(commit));
if ~strcmp(questdlg(['Create ' name '.zip from the last commit?'], 'Release', 'Yes', 'No', 'Yes'), 'Yes')
    disp('Release cancelled.');
    return
end

% Export the committed files
outDir = uigetdir(fileparts(repo), 'Select the folder for the release zip');
if isequal(outDir, 0)
    disp('Release cancelled.');
    return
end
zipFile = fullfile(outDir, [name '.zip']);
assert(~isfile(zipFile), '%s already exists.', zipFile);
[failed, msg] = system(sprintf(['%sarchive --format=zip --prefix=%s/ -o "%s" HEAD -- . ' ...
    '":(exclude,glob)**/*-do_not_publish/**" ":(exclude,glob)**/*-do_not_publish*" ":(exclude).gitignore"'], git, name, zipFile));
assert(~failed, 'The export failed: %s', msg);

details = dir(zipFile);
fprintf('Created %s (%.0f MB)\n', zipFile, details.bytes / 1e6);
disp('=============================')
